/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#include "agx_21b91_controller.h"
#ifdef AGX_ABI_HOST_TEST
#include <string.h>
#else
#include <linux/string.h>
#endif

int agx21_ratio_f32(u32 n, u32 d, u32 *bits)
{
 u64 scaled, q, rem;
 int exponent=0, shift;
 if (!bits || !d || n>0x1000000 || d>0x1000000) return -1;
 if (!n) { *bits=0; return 0; }
 /* Find floor(log2(n/d)) without floating point or overflowing a u32. */
 if (n>=d) {
  while ((u64)d << (exponent+1) <= n) exponent++;
 } else {
  while ((u64)n << -exponent < d) exponent--;
 }
 shift=23-exponent;
 if (shift>=0) { scaled=(u64)n << shift; q=scaled/d; rem=scaled%d; }
 else {
  u64 denominator=(u64)d << -shift;
  q=n/denominator; rem=n%denominator;
  if (rem*2>denominator || (rem*2==denominator && (q&1))) q++;
  goto rounded;
 }
 if (rem*2>d || (rem*2==d && (q&1))) q++;
rounded:
 if (q==0x1000000) { q>>=1; exponent++; }
 *bits=((u32)(exponent+127)<<23)|((u32)q&0x7fffff);
 return 0;
}

static u32 property(const struct agx21_power_tables *p, unsigned int i, u32 fallback)
{
 return p->policy_present & (1ULL<<i) ? p->policy[i] : fallback;
}
static void le32(u8 *p, u32 value)
{
 unsigned int i;
 for (i=0;i<4;i++) p[i]=(u8)(value>>(8*i));
}
static void le64(u8 *p, u64 value)
{
 le32(p,(u32)value); le32(p+4,(u32)(value>>32));
}
static int finite_bits(u32 bits) { return (bits&0x7f800000)!=0x7f800000; }
static int multiply_f32(u32 a,u32 b,u32 *out);

int agx21_write_se_controller_sparse(u8 *hwa, size_t size,
 const struct agx21_power_tables *p)
{
 u32 sample, tc0=9, tc1, ratio0, ratio1, inverse0, inverse1;
 u32 inactive, engagement, reset, kp0, kp1, max, sample_float;
 u32 ki0, ki1, sample_ratio, scaled_ki0, scaled_ki1;
 unsigned long a=(unsigned long)hwa,b=(unsigned long)p;
 if(!hwa||!p||size<4704||a>~0UL-size||b>~0UL-sizeof(*p)||
    (a<b+sizeof(*p)&&b<a+size)||p->states<2||p->states>16||
    p->policy_present>>AGX21_POLICY_WORDS||!(p->policy_present&(1ULL<<12)))return -1;
 /* Native setup 0x84633b0 gives tc=(9,3). 0x846380c obtains the
  * millisecond power-sample period; J171 ADT provides it explicitly. */
 sample=property(p,12,0);tc1=property(p,49,3);
 inactive=property(p,50,2500);engagement=property(p,48,0xffffffffU);
 reset=property(p,55,50);kp0=property(p,53,0xc0a00000U);
 kp1=property(p,54,0xc1200000U);max=100*(p->states-1);
 ki0=property(p,51,0xc2480000U);ki1=property(p,52,0xc2c80000U);
 if(!sample||sample>1000||!tc1||tc1>10000||
    !property(p,2,1)||property(p,2,1)>=p->states||
    (u64)24000*sample*tc1>0xffffffffU||
    !finite_bits(kp0)||!finite_bits(kp1)||
    !finite_bits(ki0)||!finite_bits(ki1)||
    agx21_ratio_f32(tc0-1,tc0,&ratio0)||
    agx21_ratio_f32(tc1-1,tc1,&ratio1)||
    agx21_ratio_f32(1,tc0,&inverse0)||
    agx21_ratio_f32(1,tc1,&inverse1)||
    agx21_ratio_f32(1000*sample,1,&sample_float)||
    agx21_ratio_f32(sample,1000,&sample_ratio)||
    multiply_f32(ki0&0x7fffffffU,sample_ratio,&scaled_ki0)||
    multiply_f32(ki1&0x7fffffffU,sample_ratio,&scaled_ki1))return -1;
 scaled_ki0|=ki0&0x80000000U;scaled_ki1|=ki1&0x80000000U;
 /* Publisher 0x845ebac, native +0x846380c..0x8463a9c. Leave
  * all other SE fields that depend on untraced inputs alone. */
 le32(hwa+4332,(sample/2+33)/sample);
 le32(hwa+4336,1000*sample);
 le32(hwa+4340,inactive);
 le32(hwa+4344,0);
 le32(hwa+4348,engagement);le32(hwa+4352,reset);
 le32(hwa+4360,50);
 /* The exact 21B91 kernelcache contains 0x578,0x578,0,1 at
  * xmmword_FFFFFFF0070CD790; producer 0x846389c copies that vector
  * to +5632 before publisher 0x845ebac selects +5644/+5632/+5636. */
 le32(hwa+4364,1);
 le32(hwa+4372,ratio0);le32(hwa+4376,ratio1);
 le32(hwa+4380,inverse0);le32(hwa+4384,inverse1);
 /* Producer 0x8463860: float32x2(SE ki) * ((float)sample/1000),
  * publisher 0x845ebac copies the resulting lanes to these offsets. */
 le32(hwa+4388,scaled_ki0);le32(hwa+4392,scaled_ki1);
 le32(hwa+4396,0);le32(hwa+4400,0x47800000U);
 le32(hwa+4404,kp0);le32(hwa+4408,kp1);
 le32(hwa+4416,100);le32(hwa+4420,max);
 /* setupConfig 0x8446ed0 stores 100*base_perf_state at a1+2336;
  * SE producer 0x84638b0 copies it to a1+5696 and publisher
  * 0x845ebac copies that word to HWA+4424. */
 le32(hwa+4424,100*property(p,2,1));
 le32(hwa+4428,0x578);le32(hwa+4432,sample_float);
 le32(hwa+4436,0x578);le32(hwa+4440,0);
 le32(hwa+4444,sample*tc0);le32(hwa+4448,sample*tc1);
 le64(hwa+4452,24000ULL*sample*tc0);
 le64(hwa+4460,24000ULL*sample*tc1);
 le32(hwa+4476,0);
 le32(hwa+4472,0x47800000U);
 /* The non-zone policy block immediately following SE is emitted by
  * 0x845ebac (0x846314..0x846384) before the SE structure. Its only
  * live dynamic input here is the native controller base p-state. */
 memset(hwa+4296,0,16);le32(hwa+4328,0);
 le64(hwa+4512,0);le32(hwa+4524,0);le32(hwa+4532,0);
 le32(hwa+4540,0);le64(hwa+4548,0x4780000000000000ULL);
 le32(hwa+4556,0);le32(hwa+4564,0);
 le32(hwa+4568,0x20000);le32(hwa+4572,100*property(p,2,1));
 le64(hwa+4576,0);le64(hwa+4584,0);
 le32(hwa+4628,0);le32(hwa+4636,0);
 memset(hwa+4664,0,40);
 return 0;
}

int agx21_write_primary_controller(u8 *hwa, size_t size,
 const struct agx21_power_tables *p, u64 initial_counter)
{
 u32 max, max_power, duty, base, period, ticks, tc, perf_tc[2], limiter;
 u32 ki, kp, clamp, perf_ki[2], perf_kp[2], perf_clamp, drop, min_util;
 u32 ratio, inverse, perf_ratio[2], perf_inverse[2], limiter_ratio, limiter_inverse;
 u32 clamp_float, max_power_float, perf_clamp_float, perf_scale, gain_ratio;
 unsigned long a=(unsigned long)hwa, b=(unsigned long)p;
 unsigned int i;
 if (!hwa || !p || size<0x4358 || a>~0UL-size || b>~0UL-sizeof(*p) ||
     (a<b+sizeof(*p) && b<a+size) || p->states<2 || p->states>16 ||
     p->tables<1 || p->tables>8 || p->policy_present>>AGX21_POLICY_WORDS)
  return -1;
 max=(p->states-1)*100;
 max_power=property(p,0,property(p,1,4070));
 duty=property(p,18,40); base=property(p,2,1);
 period=property(p,12,0);
 ticks=property(p,20,0);
 if (p->policy_present&(1ULL<<20)) period=ticks/24000;
 else {
  /* Do not invent configureDevice's period default if DT supplies neither. */
  if (!(p->policy_present&(1ULL<<12)) || period>0xffffffffU/24000) return -1;
  ticks=period*24000;
 }
 tc=property(p,56,313);
 ki=property(p,16,1017484678); kp=property(p,19,1084821467);
 clamp=property(p,17,0);
 perf_tc[0]=property(p,4,5); perf_tc[1]=property(p,5,50);
 perf_ki[0]=property(p,6,0x40fca970); perf_ki[1]=property(p,7,0x3e4a2121);
 perf_kp[0]=property(p,10,0x416b53d1); perf_kp[1]=property(p,11,0x40db53d0);
 perf_clamp=property(p,8,0); drop=property(p,3,0);
 limiter=property(p,9,5); min_util=property(p,57,95);
 /* This bounded first-test implementation rejects unsupported ranges rather
  * than silently changing native integer->float rounding or dividing by zero. */
 if (!max_power || max_power>0x1000000 || duty>100 || !base ||
     base>=p->states || !ticks || !period || clamp>0x1000000 ||
     perf_clamp>0x1000000 || min_util>100 || !finite_bits(ki) || !finite_bits(kp)) return -1;
 for (i=0;i<2;i++) {
  if (!perf_tc[i] || !finite_bits(perf_ki[i]) || !finite_bits(perf_kp[i]) ||
      agx21_ratio_f32(perf_tc[i]-1,perf_tc[i],&perf_ratio[i]) ||
      agx21_ratio_f32(1,perf_tc[i],&perf_inverse[i])) return -1;
 }
 if (!limiter || agx21_ratio_f32(tc-1,tc,&ratio) ||
     agx21_ratio_f32(1,tc,&inverse) ||
     agx21_ratio_f32(limiter-1,limiter,&limiter_ratio) ||
     agx21_ratio_f32(1,limiter,&limiter_inverse) ||
     agx21_ratio_f32(clamp,1,&clamp_float) ||
     agx21_ratio_f32(max_power,1,&max_power_float) ||
     agx21_ratio_f32(perf_clamp,1,&perf_clamp_float) ||
     agx21_ratio_f32(100*(p->states-1-base),95,&perf_scale) ||
     agx21_ratio_f32(max,max_power,&gain_ratio)) return -1;
 /* All framing and arithmetic checks precede writes. Native sparse writes
  * intentionally leave capability vectors, zone/SE policy and power curves
  * untouched. This function alone never marks InitData ready. */
 le32(hwa+4,ticks); le32(hwa+8,ticks); le64(hwa+16964,initial_counter);
 le64(hwa+12,0x400000000ULL); le64(hwa+20,1065353216);
 le64(hwa+44,0x100000001ULL); le32(hwa+52,0); le32(hwa+84,100);
 le32(hwa+1628,0); le32(hwa+1636,ratio); le32(hwa+1644,inverse);
 le32(hwa+1652,ki); le32(hwa+1660,clamp_float);
 le32(hwa+1664,max_power_float); le32(hwa+1668,kp);
 le32(hwa+1676,gain_ratio|0x80000000U);
 le32(hwa+1680,duty-max); le32(hwa+1684,0); le32(hwa+1688,max);
 le32(hwa+1696,0); le32(hwa+1700,max_power); le32(hwa+1748,max);
 le32(hwa+1956,1); le32(hwa+1960,drop);
 for (i=0;i<2;i++) {
  le32(hwa+1964+4*i,perf_ratio[i]); le32(hwa+1972+4*i,perf_inverse[i]);
  le32(hwa+1980+4*i,perf_ki[i]); le32(hwa+1996+4*i,perf_kp[i]);
 }
 le32(hwa+1988,perf_clamp_float); le32(hwa+1992,0x42be0000);
 le32(hwa+2004,perf_scale); le32(hwa+2008,base*100); le32(hwa+2012,max);
 le32(hwa+2016,base*100); le32(hwa+2024,0); le32(hwa+2028,min_util);
 le32(hwa+1928,min_util); le32(hwa+2076,base*100);
 /* 2336..2343 contains base plus adjacent native state; preserve high word. */
 le32(hwa+2144,0x42c80000); le32(hwa+2148,max); le32(hwa+2152,0);
 le32(hwa+2156,limiter_ratio); le32(hwa+2160,limiter_inverse);
 le32(hwa+3040,max);
 return 0;
}

/* Positive finite normal binary32 multiplication, nearest/even, integer only.
 * The bounded voltage/frequency inputs below cannot require subnormal output.
 */
static int multiply_f32(u32 a,u32 b,u32 *out)
{
 u64 product,q,remainder,half;unsigned int shift;int e;
 if(!out||(a|b)&0x80000000U||!finite_bits(a)||!finite_bits(b))return -1;
 if(!a||!b){*out=0;return 0;}
 if(!(a&0x7f800000U)||!(b&0x7f800000U))return -1;
 product=(u64)((a&0x7fffffU)|0x800000U)*((b&0x7fffffU)|0x800000U);
 e=(int)(a>>23)+(int)(b>>23)-254;
 shift=(product&(1ULL<<47))?24:23;
 if(shift==24)e++;
 q=product>>shift;remainder=product&((1ULL<<shift)-1);half=1ULL<<(shift-1);
 if(remainder>half||(remainder==half&&(q&1)))q++;
 if(q==0x1000000){q>>=1;e++;}
 if(e< -126||e>127)return -1;
 *out=((u32)(e+127)<<23)|((u32)q&0x7fffffU);return 0;
}
static int floor_f32(u32 bits,u32 *out)
{
 int e=(int)(bits>>23)-127;u64 mantissa=(bits&0x7fffffU)|0x800000U;
 if(bits&0x80000000U||!finite_bits(bits))return -1;
 if(!bits||e<0){*out=0;return 0;}
 if(e>=32)return -1;
 *out=e>=23?(u32)(mantissa<<(e-23)):(u32)(mantissa>>(23-e));return 0;
}
int agx21_write_transfer_tables(u8 *hwb,size_t size,
 const struct agx21_power_tables *p)
{
 u32 power[AGX21_MAX_PSTATES]={0},linear[AGX21_MAX_PSTATES]={0};
 u32 i,j,base,v,squared,freq,value,denominator;
 unsigned long a=(unsigned long)hwb,b=(unsigned long)p;
 if(!hwb||!p||size<AGX21_HWDATA_SIZE||p->states<2||p->states>16||
    p->tables!=1||a>~0UL-size||b>~0UL-sizeof(*p)||
    (a<b+sizeof(*p)&&b<a+size))return -1;
 base=property(p,2,1);
 if(!base||base>=p->states||p->mhz[0])return -1;
 for(i=0;i<p->states;i++){
  if(p->mhz[i]>4096||!p->core[i*8]||p->core[i*8]>4096||
     (i&&p->mhz[i]<=p->mhz[i-1]))return -1;
  /* The OF importer duplicates the sole native voltage column, not zeros. */
  for(j=1;j<8;j++)if(p->core[i*8+j]!=p->core[i*8])return -1;
  if(agx21_ratio_f32(p->core[i*8],1000,&v)||
     multiply_f32(v,v,&squared)||agx21_ratio_f32(p->mhz[i],1,&freq)||
     multiply_f32(squared,freq,&value)||floor_f32(value,&power[i]))return -1;
 }
 denominator=power[p->states-1];if(!denominator)return -1;
 for(i=0;i<p->states;i++){
  if(power[i]>denominator)return -1;
  power[i]=(u32)((u64)100*power[i]/denominator);
 }
 denominator=p->mhz[p->states-1]-p->mhz[base];
 if(base!=p->states-1){
  if(!denominator)return -1;
  for(i=base;i<p->states;i++)linear[i]=(u32)((u64)100*(p->mhz[i]-p->mhz[base])/denominator);
 }
 linear[p->states-1]=100;
 for(i=0;i<16;i++){
  le32(hwb+4188+4*i,power[i]);le32(hwb+4252+4*i,linear[i]);
 }
 return 0;
}
