/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#include "agx_21b91_hwdata.h"
#ifdef AGX_ABI_HOST_TEST
#include <string.h>
#else
#include <linux/string.h>
#endif
static void le32(u8 *p,u32 v)
{
 unsigned int i;for(i=0;i<4;i++)p[i]=(u8)(v>>(8*i));
}
static void le64(u8 *p,u64 v)
{
 le32(p,(u32)v);le32(p+4,(u32)(v>>32));
}
static u32 rd32(const u8 *p)
{
 return (u32)p[0]|((u32)p[1]<<8)|((u32)p[2]<<16)|((u32)p[3]<<24);
}
static u64 rd64(const u8 *p)
{
 return (u64)rd32(p)|((u64)rd32(p+4)<<32);
}
int agx21_reset_native_hwa(u8 *hwa,size_t hwa_size)
{
 u64 retained;
 unsigned long a=(unsigned long)hwa;
 if(!hwa||hwa_size<AGX21_HWDATA_A_SIZE||
    a>~0UL-hwa_size)return -1;
 /* Publisher 0x845ebd8..0x845ec18 and callee 0x844280c..0x8442814:
  * preserve +0x4338, clear exactly 0x4358 bytes, then restore it. */
 retained=rd64(hwa+0x4338);
 memset(hwa,0,AGX21_HWDATA_A_SIZE);
 le64(hwa+0x4338,retained);
 return 0;
}
int agx21_write_j171_perf_boost_defaults(u8 *hwa,size_t hwa_size)
{
 unsigned long a=(unsigned long)hwa;
 if(!hwa||hwa_size<1956||a>~0UL-hwa_size)return -1;
 /* Firmware setup 0x8461f84, 0x84621c4..0x84622d0 and
  * AGXFirmware::setupConfig 0x8446e80; publisher 0x845ebac.
  * J171 ADT omits the three perf-boost properties. The first word
  * of xmmword_0xfffffff0070cd770 is 6, confirmed from kernelcache. */
 le32(hwa+1624,625);
 le32(hwa+1936,100);
 le32(hwa+1940,25);
 le32(hwa+1944,6);
 le32(hwa+1952,6);
 return 0;
}
static u32 u32_f32_bits(u32 n)
{
 unsigned int top=0,shift;u32 sig,remainder,half;
 if(!n)return 0;
 while(top<31&&(n>>(top+1)))top++;
 if(top<=23)return ((top+127)<<23)|((n<<(23-top))&0x7fffffU);
 shift=top-23;sig=n>>shift;
 remainder=n&((1U<<shift)-1);half=1U<<(shift-1);
 if(remainder>half||(remainder==half&&(sig&1)))sig++;
 if(sig==(1U<<24)){sig>>=1;top++;}
 return ((top+127)<<23)|(sig&0x7fffffU);
}
int agx21_copy_native_fast_die0_policy(u8 *hwa,size_t hwa_size,
 const u8 *accelerator,size_t accelerator_size)
{
 unsigned long d=(unsigned long)hwa,s=(unsigned long)accelerator;
 u32 f;
 if(!hwa||!accelerator||hwa_size<2368||accelerator_size<4868||
    d>~0UL-hwa_size||s>~0UL-accelerator_size||
    (d<s+accelerator_size&&s<d+hwa_size))return -1;
 /* Publisher 0x845ebac, saved decompile lines 1005..1102.
  * This preserves the decompiler's non-contiguous store order and
  * its zero-sensitive source fallbacks. No source defaults are guessed. */
 le32(hwa+2216,0);le64(hwa+2220,rd64(accelerator+4752));
 le32(hwa+2228,rd32(accelerator+4836) ? rd32(accelerator+4836)
                                   : rd32(accelerator+4768));
 le32(hwa+2232,rd32(accelerator+4844) ? rd32(accelerator+4840)
                                   : rd32(accelerator+4784));
 le32(hwa+2236,rd32(accelerator+4796));le32(hwa+2240,0);
 le32(hwa+2248,rd32(accelerator+4788));
 le32(hwa+2256,rd32(accelerator+4792));
 f=rd32(accelerator+4856);
 le32(hwa+2264,(f&0x7fffffffU) ? f : rd32(accelerator+4804));
 le32(hwa+2272,u32_f32_bits(rd32(accelerator+4808)));
 le32(hwa+2276,u32_f32_bits(rd32(accelerator+4812)));
 f=rd32(accelerator+4852);
 le32(hwa+2280,(f&0x7fffffffU) ? f : rd32(accelerator+4800));
 le32(hwa+2288,rd32(accelerator+4816));
 le64(hwa+2292,rd64(accelerator+4820));
 le32(hwa+2300,rd32(accelerator+4828));
 le32(hwa+2304,rd32(accelerator+4776));
 le32(hwa+2308,0);
 le32(hwa+2312,rd32(accelerator+4832) ? rd32(accelerator+4832)
                                   : rd32(accelerator+4764));
 le32(hwa+2352,0);le32(hwa+2356,rd32(accelerator+4860));
 le32(hwa+2360,rd32(accelerator+4828));
 le32(hwa+2364,rd32(accelerator+4864));
 return 0;
}
int agx21_init_j171_fast_die0_control(u8 *firmware,size_t size,
 u64 native_sensor_mask,u32 states,u32 min_duty)
{
 unsigned long p=(unsigned long)firmware;
 u8 record[32];
 u32 max;
 if(!firmware||size<4868||p>~0UL-size||
    states<2||states>16||min_duty>100)return -1;
 if(agx21_write_j171_fast_die0(record,sizeof(record),native_sensor_mask))
  return -1;
 max=100*(states-1);
 /* setup 0x8463028..0x84631d8, J171 sample period=16, target=101,
  * release=80, delta=0, Kp=5.0 and Ki=200.0. Float32
  * (16/1000)*200 = 3.2, bits 0x404ccccd on the native path.
  * The setter at 0x84526fc may replace fields later; this models
  * only the no-setter initial state and does not forbid overrides. */
 memset(firmware+4752,0,116);
 memcpy(firmware+4752,record,8);
 le32(firmware+4760,16);
 le32(firmware+4764,10100);
 le32(firmware+4768,8000);
 le32(firmware+4772,10100);
 le32(firmware+4776,0);
 le32(firmware+4780,8000);
 le32(firmware+4784,0);
 le32(firmware+4788,0);
 le32(firmware+4792,0x3f800000U);
 le32(firmware+4796,4);
 le32(firmware+4800,0x40a00000U);
 le32(firmware+4804,0x404ccccdU);
 le32(firmware+4808,0);
 le32(firmware+4812,0x10000U);
 le32(firmware+4816,0);
 le32(firmware+4820,min_duty);
 le32(firmware+4824,max);
 le32(firmware+4828,max);
 return 0;
}
int agx21_copy_native_accelerator_policy(u8 *hwa,size_t hwa_size,
 const u8 *accelerator,size_t accelerator_size)
{
 unsigned long d=(unsigned long)hwa,s=(unsigned long)accelerator;
 if(!hwa||!accelerator||hwa_size<AGX21_HWDATA_A_SIZE||
    accelerator_size<5560||d>~0UL-hwa_size||s>~0UL-accelerator_size||
    (d<s+accelerator_size&&s<d+hwa_size))return -1;
 /* Exact stores in iPad 21B91 publisher 0x845ebac: the 64-byte vector
  * precedes the qword copied from a later source offset. No default
  * values are manufactured for the accelerator's runtime policy. */
 le32(hwa+16768,0);
 memcpy(hwa+16784,accelerator+5480,64);
 memcpy(hwa+16776,accelerator+5544,8);
 memcpy(hwa+16848,accelerator+5552,4);
 memcpy(hwa+16772,accelerator+5556,4);
 return 0;
}
int agx21_begin_native_resource_map(u8 *hwa,size_t hwa_size,
 const u8 *g11p,size_t g11p_size)
{
 unsigned long d=(unsigned long)hwa,s=(unsigned long)g11p;
 if(!hwa||!g11p||hwa_size<15008||g11p_size<7196||
    d>~0UL-hwa_size||s>~0UL-g11p_size||
    (d<s+g11p_size&&s<d+hwa_size))return -1;
 /* Publisher 0x845ff98..0x845ffa8: x0=HWA+0x1490, x1=0x2610.
  * The zero routine 0x7c84b40 uses x1 as its byte count. Following
  * direct stores use the separate G11P object at *(firmware+496).
  * This is only the resource-map prefix; the conditional indexed loop
  * beginning at HWA+6812 must be constructed separately. */
 memset(hwa+5264,0,0x2610);
 le64(hwa+6800,rd64(g11p+6408));
 le32(hwa+6808,rd32(g11p+6416));
 le32(hwa+15004,rd32(g11p+7192));
 return 0;
}
int agx21_write_j171_polynomial_map(u8 *hwa,size_t hwa_size,
 const u8 *pmgr_data,size_t pmgr_size)
{
 unsigned long d=(unsigned long)hwa,s=(unsigned long)pmgr_data;
 size_t off=0;
 u64 mask=0;
 if(!hwa||hwa_size<AGX21_HWDATA_A_SIZE||d>~0UL-hwa_size||
    pmgr_size>65536||((pmgr_size!=0)!=!!pmgr_data)||
    (pmgr_size&&(s>~0UL-pmgr_size||
     (d<s+pmgr_size&&s<d+hwa_size))))return -1;
 /* Native G11P configureDevice third parser branch: each OSData record
  * is {u32 index,u32 byte_count,u32 words[byte_count/4]}. Its +1960 and
  * +1968 methods both return zero on J171 A0/B0. Validate the *whole*
  * input before changing any HWA bytes. Firmware reads only 21 words. */
 while(off<pmgr_size){
  u32 index,bytes;
  if(pmgr_size-off<8)return -1;
  index=rd32(pmgr_data+off);bytes=rd32(pmgr_data+off+4);
  if(index>=64||bytes<4||(bytes&3)||bytes>pmgr_size-off-8)return -1;
  mask|=1ULL<<index;
  off+=8+bytes;
 }
 /* Publisher first clears +5264..15007, then copies the G11P mask,
  * constant +6416=1, and per-index count/data/trailer records. */
 memset(hwa+5264,0,0x2610);
 le64(hwa+6800,mask);
 le32(hwa+6808,1);
 off=0;
 while(off<pmgr_size){
  u32 index=rd32(pmgr_data+off),bytes=rd32(pmgr_data+off+4);
  u32 count=bytes/4>21?21:bytes/4;
  u8 *record=hwa+6812+120*index;
  /* Duplicate index replaces the prior allocated pointer in native
   * configureDevice; final record wins. Unused coefficient bytes remain
   * zero from the resource-map clear. */
  memset(record,0,92);
  le32(record,count);
  memcpy(record+4,pmgr_data+off+8,4*count);
  off+=8+bytes;
 }
 return 0;
}
int agx21_copy_native_accelerator_tables(u8 *hwa,size_t hwa_size,
 const u8 *accelerator,size_t accelerator_size)
{
 unsigned long d=(unsigned long)hwa,s=(unsigned long)accelerator;
 if(!hwa||!accelerator||hwa_size<AGX21_HWDATA_A_SIZE||
    accelerator_size<6372||d>~0UL-hwa_size||s>~0UL-accelerator_size||
    (d<s+accelerator_size&&s<d+hwa_size))return -1;
 /* Native 0x845ebac: three contiguous accelerator table families.
  * Decompiled vector stores appear out of order but cover each span
  * exactly once, with no transformation or overlap. */
 memcpy(hwa+2388,accelerator+4868,512);
 memcpy(hwa+4752,accelerator+5860,512);
 return 0;
}
int agx21_write_j171_fast_die0(u8 *dst,size_t size,u64 native_sensor_mask)
{
 unsigned long p=(unsigned long)dst;
 if(!dst||size<32||p>~0UL-size)return -1;
 /* 0x8411050 (G11P A0/B0 vtable+0x948): mask64 is absent on the
  * captured J171 ADT; legacy mask=8 is ANDed with accelerator+0x1908.
  * target=101 is converted u32->float32; release-temp is absent -> 80;
  * prop-tgt-delta is absent -> 0; proportional/integral gains are
  * present binary32 values 5.0 and 200.0. */
 le64(dst,native_sensor_mask&8ULL);
 le32(dst+8,0x42ca0000U);
 le32(dst+12,80);
 le32(dst+16,0);
 le32(dst+20,0);
 le32(dst+24,0x40a00000U);
 le32(dst+28,0x43480000U);
 return 0;
}
int agx21_write_j171_sochot_source(u8 *dst,size_t size,u64 native_sensor_mask)
{
 unsigned long p=(unsigned long)dst;
 if(!dst||size<0x10c||p>~0UL-size)return -1;
 /* 0x8410f84 (G11P A0/B0 vtable+0x950): gpu-sochot-temp is absent
  * in the captured J171 ADT, selecting the native default 0x78. */
 le64(dst,native_sensor_mask);
 le32(dst+8,0x78);
 memset(dst+0xc,0,0x100);
 return 0;
}
int agx21_init_j171_sochot_tables(u8 *accelerator,size_t size,
 u64 native_sensor_mask)
{
 unsigned long p=(unsigned long)accelerator;
 if(!accelerator||size<6372||p>~0UL-size)return -1;
 /* Setup 0x8463ad8 passes a1+5848 to slot +0x950. Its final 256
  * zero bytes occupy +5860..6115. Setup 0x8463ae8..0x8463b40
  * copies those bytes into +6116..6371, so the publisher's entire
  * 512-byte source table is zero for this board configuration. */
 agx21_write_j171_sochot_source(accelerator+5848,size-5848,
                                native_sensor_mask);
 memcpy(accelerator+6116,accelerator+5860,256);
 return 0;
}
int agx21_copy_native_sochot_prefix(u8 *hwa,size_t hwa_size,
 const u8 *firmware,size_t firmware_size)
{
 unsigned long d=(unsigned long)hwa,s=(unsigned long)firmware;
 if(!hwa||!firmware||hwa_size<4752||firmware_size<5860||
    d>~0UL-hwa_size||s>~0UL-firmware_size||
    (d<s+firmware_size&&s<d+hwa_size))return -1;
 /* Publisher 0x845ebac, stores at saved decompile lines 1128..1130.
  * The source is AGXArmFirmware a1, NOT *(a1+496) (G11P accelerator).
  * Copy source bytes rather than assuming a zero sensor mask or forcing
  * the J171 default: later firmware-state updates remain observable. */
 memcpy(hwa+4736,firmware+5848,12);
 le32(hwa+4748,1);
 return 0;
}
int agx21_init_j171_fast_die0_table(u8 *accelerator,size_t size)
{
 unsigned long p=(unsigned long)accelerator;
 if(!accelerator||size<5380||p>~0UL-size)return -1;
 /* Setup 0x8462fd0..0x8462fec initializes v157..v172 to zero;
  * slot +0x948 writes only v155/v156 (32 bytes). Stores at
  * 0x84630e8..0x8463178 and 0x84631c0..0x84631c4 copy only those
  * untouched zero vectors into +4868..+5379. */
 memset(accelerator+4868,0,512);
 return 0;
}
int agx21_write_j171_sample_period(u8 *accelerator,size_t size)
{
 unsigned long p=(unsigned long)accelerator;
 if(!accelerator||size<7460||p>~0UL-size)return -1;
 /* configureDevice 0x8416be0: v4=a1+5440. The default qword
  * store to v4+2012 is therefore a1+7452, not another object.
  * J171 has gpu-power-sample-period=16 and lacks the AIC-clks
  * override. The absent-AIC path sets +7456 to 24000*+7452. */
 le32(accelerator+7452,16);
 le32(accelerator+7456,384000);
 return 0;
}
int agx21_write_native_hwb_controls(u8 *hwb,size_t size,u32 sample_ms)
{
 unsigned long p=(unsigned long)hwb;
 if(!hwb||size<AGX21_HWDATA_SIZE||p>~0UL-size||
    !sample_ms||sample_ms>1000)return -1;
 /* Native ChinookV2 publisher 0x846089c..0x8461110. These are
  * explicit stores; feature words copied from the accelerator stay
  * untouched, rather than borrowing XS/G13 capability bits. */
 le32(hwb+2660,0);le32(hwb+2664,24000);
 le32(hwb+2672,sample_ms);le32(hwb+2680,1);
 le64(hwb+2684,0x100000001ULL);
 le32(hwb+2708,0);le32(hwb+2716,31);
 le32(hwb+2732,0);le32(hwb+2736,0);le32(hwb+2744,0);
 /* Exact iPad 21B91 AGXG11P __TEXT.__const at 0xfffffff0070cd780,
  * copied by native publisher 0x84608e8. */
 le32(hwb+2760,0);le32(hwb+2764,1);
 le32(hwb+2768,1);le32(hwb+2772,0);
 le32(hwb+2776,0);le32(hwb+2800,0);
 memset(hwb+2860,0,20);
 /* configureDevice 0x8417164 zeros accelerator+1416/+1420;
  * publisher 0x8460bc0..bd0 copies them to +6072/+6076. */
 le32(hwb+6068,0);le32(hwb+6072,0);le32(hwb+6076,0);
 le32(hwb+6096,0);
 le64(hwb+6124,0);le32(hwb+6108,0);
 le32(hwb+6112,1);le32(hwb+6136,1);
 le32(hwb+6140,1);le64(hwb+6152,0x100000001ULL);
 memset(hwb+6168,0xff,48);le32(hwb+6216,0);
 le64(hwb+6220,0);le32(hwb+6228,0);
 return 0;
}
int agx21_write_native_slot_masks(u8 *hwb,size_t size,u32 sgx_4018)
{
 unsigned long p=(unsigned long)hwb;
 u32 gtp=(sgx_4018>>16)&15,frg=(sgx_4018>>20)&15;
 if(!hwb||size<AGX21_HWDATA_SIZE||p>~0UL-size)return -1;
 /* 0x8469f48 stores (SGX+4018>>16)&15 and >>20&15 into the
  * accelerator capability record. 0x843c4f4 initializes CDMSlots=1.
  * 0x8460bf4..0x8460c10 maps counts to contiguous low-bit masks. */
 le32(hwb+6080,(1U<<gtp)-1);
 le32(hwb+6084,(1U<<frg)-1);
 le32(hwb+6088,1);
 return 0;
}
int agx21_write_native_bootstrap_fields(u8 *hwb,size_t hwb_size,
 u8 *region_c,size_t region_c_size)
{
 unsigned long b=(unsigned long)hwb,c=(unsigned long)region_c;
 if(!hwb||!region_c||hwb_size<AGX21_HWDATA_SIZE||
    region_c_size<AGX21_REGION_C_SIZE||
    b>~0UL-hwb_size||c>~0UL-region_c_size||
    (b<c+region_c_size&&c<b+hwb_size))return -1;
 /* Native 0x8444288: iPad 21B91 __TEXT.__const at
  * 0xfffffff0070cd760 is [0,0x14,0xffc00000,0]. */
 le32(hwb+0,0);le32(hwb+4,0x14);
 le32(hwb+8,0xffc00000U);le32(hwb+12,0);
 le64(hwb+0x10,0x1100000000ULL);
 le64(hwb+0x18,0x1100000000ULL);
 le64(hwb+0x20,0x18ffff8000ULL);
 /* Native 0x8444184..0x8444234 initializes Region C's control words.
  * C+0 depends on a device feature bit, so preserve that byte range. */
 le32(region_c+4,0);le32(region_c+0xc,0);
 le32(region_c+0x14,0);le32(region_c+0x18,0);
 le32(region_c+0x38,120);le32(region_c+0x44,0);
 return 0;
}
int agx21_write_badapple_power_mode(u8 *hwb,size_t hwb_size)
{
 unsigned long b=(unsigned long)hwb;
 if(!hwb||hwb_size<AGX21_HWDATA_SIZE||b>~0UL-hwb_size)return -1;
 /* 21B91 firmware sub_21D4C reads these at InitData, then sub_AC10
  * gates the Fender state-change call on both values being nonzero.
  * Deliberately overrides Apple's J171 no-gpc=absent path (first=0).
  * BadApple XS uses 0x958/0x960; copying those offsets here is wrong. */
 le32(hwb+0xa38,1);
 le32(hwb+0xa40,1);
 return 0;
}
int agx21_copy_region_c_policy(u8 *region_c,size_t region_c_size,
 const u8 *hardware_a,size_t hardware_a_size)
{
 const size_t dst_off=0xcc,src_off=0x3aa4,bytes=0x6d8;
 unsigned long d=(unsigned long)region_c,a=(unsigned long)hardware_a;
 if(!region_c||!hardware_a||region_c_size<AGX21_REGION_C_SIZE||
    hardware_a_size<AGX21_HWDATA_A_SIZE||
    d>~0UL-region_c_size||a>~0UL-hardware_a_size||
    (d<a+hardware_a_size&&a<d+region_c_size))return -1;
 /* Native 0x845ebac, stores 0x846314..0x84665c: C+0xcc..0x7a3
  * copies HWA+0x3aa4..0x417b. Includes the two 64-qword loops.
  * C+0x7dc and later catalogue pointers are outside this range. */
 memcpy(region_c+dst_off,hardware_a+src_off,bytes);
 return 0;
}
int agx21_prepare_region_c_mirror(u8 *region_c,size_t region_c_size,
 u8 *hardware_a,size_t hardware_a_size)
{
 unsigned long d=(unsigned long)region_c,a=(unsigned long)hardware_a;
 if(!region_c||!hardware_a||region_c_size<AGX21_REGION_C_SIZE||
    hardware_a_size<AGX21_HWDATA_A_SIZE||
    d>~0UL-region_c_size||a>~0UL-hardware_a_size||
    (d<a+hardware_a_size&&a<d+region_c_size))return -1;
 /* x1 = HWA+0x3aa0 at 0x84602cc; both G11 vtables dispatch to
  * 0x8410d24, which bzeroes 1760 bytes. The subsequent copy consumes
  * HWA+0x3aa4..0x417b, wholly inside that cleared range. */
 memset(hardware_a+0x3aa0,0,0x6e0);
 return agx21_copy_region_c_policy(region_c,region_c_size,
                                  hardware_a,hardware_a_size);
}
int agx21_write_region_c_keepalive(u8 *region_c,size_t region_c_size,
 u32 perf_threshold,u32 off_threshold)
{
 unsigned long c=(unsigned long)region_c;
 if(!region_c||region_c_size<AGX21_REGION_C_SIZE||
    c>~0UL-region_c_size)return -1;
 /* G11P configureDevice 0x84178a0..0x8417998 defaults both to 100,
  * then applies optional ADT overrides. ChinookV2 publisher
  * 0x8460710..0x8460718 copies them in this order. */
 le32(region_c+0x7d4,perf_threshold);
 le32(region_c+0x7d8,off_threshold);
 return 0;
}
int agx21_write_region_c_timing(u8 *region_c,size_t region_c_size,
 u32 idle_off_ms,u32 fender_idle_off_ms,u32 early_wake_ms)
{
 unsigned long c=(unsigned long)region_c;
 if(!region_c||region_c_size<AGX21_REGION_C_SIZE||
    c>~0UL-region_c_size)return -1;
 /* 0x8461f0c sets firmware defaults, and 0x845ebac copies the selected
  * base/override values to C+0x9cc/+0x9d0/+0x9d4. Supply post-override
  * values explicitly; do not erase the runtime setter's effect. */
 le32(region_c+0x9cc,idle_off_ms);
 le32(region_c+0x9d0,fender_idle_off_ms);
 le32(region_c+0x9d4,early_wake_ms);
 return 0;
}
int agx21_write_region_c_late_defaults(u8 *region_c,size_t region_c_size)
{
 unsigned long c=(unsigned long)region_c;
 if(!region_c||region_c_size<AGX21_REGION_C_SIZE||
    c>~0UL-region_c_size)return -1;
 /* 0x8460af0, 0x8460c24..c5c, 0x8460c74, 0x8460d90..d94.
  * G11P configureDevice 0x8416f10/f14 zeros source +1476..1481,
  * copied by publisher 0x8460c34..c44 to C+0x50..0x55. */
 le32(region_c+0x9d8,0);
 le32(region_c+0x08,0);le32(region_c+0x10,0);
 le32(region_c+0x48,0);le32(region_c+0x4c,0);
 memset(region_c+0x50,0,10);
 le32(region_c+0x9e4,0);
 le32(region_c+0x3c,0);le32(region_c+0x40,0);
 return 0;
}
int agx21_write_region_c_perf_range(u8 *region_c,size_t region_c_size,
 u32 perf_states)
{
 unsigned long c=(unsigned long)region_c;
 if(!region_c||region_c_size<AGX21_REGION_C_SIZE||
    c>~0UL-region_c_size||perf_states<2||perf_states>16)return -1;
 /* J171 G11P start copies (DVMR flag is zero) the table into +12800;
  * vtable+3104 index 0 returns the effective count minus one. Setup
  * 0x844693c caches it at +2088, publisher 0x8460698 scales by 100.
  * A later setter 0x844f9c4 can supersede this initial value. */
 le32(region_c+0x88,100*(perf_states-1));
 return 0;
}
int agx21_write_j171_model_slow_policy(u8 *hwb,size_t hwb_size,
 u8 *region_c,size_t region_c_size,int model_slow)
{
 unsigned long b=(unsigned long)hwb,c=(unsigned long)region_c;
 u32 value;
 if(!hwb||!region_c||hwb_size<2672||region_c_size<AGX21_REGION_C_SIZE||
    b>~0UL-hwb_size||c>~0UL-region_c_size||
    (model_slow!=0&&model_slow!=1))return -1;
 /* Native 0x843da28 queries model-slow; 0x843dd28 sets global bit 4
  * if true. 0x8444214 writes HWB+2668, and 0x8460cdc copies it to C. */
 value=model_slow?200:1;
 le32(hwb+2668,value);
 le32(region_c+0x5e,value);
 return 0;
}
int agx21_write_j171_initial_target_policy(u8 *region_c,size_t region_c_size,
 const struct agx21_power_tables *p)
{
 unsigned long c=(unsigned long)region_c,s=(unsigned long)p;
 u32 max_power, i;
 if(!region_c||!p||region_c_size<AGX21_REGION_C_SIZE||
    c>~0UL-region_c_size||s>~0UL-sizeof(*p)||
    (c<s+sizeof(*p)&&s<c+region_c_size)||
    p->states<2||p->states>AGX21_MAX_PSTATES||p->tables!=1||
    p->mhz[0]|| (p->policy_present>>AGX21_POLICY_WORDS))return -1;
 for(i=1;i<p->states;i++)
  if(p->mhz[i]<=p->mhz[i-1]||p->mhz[i]>=65536)return -1;
 max_power=(p->policy_present&1)?p->policy[0]:
           (p->policy_present&2)?p->policy[1]:4070;
 if(!max_power||max_power>0x1000000||
    ((p->policy_present&(1ULL<<18))&&p->policy[18]>100))return -1;
 /* Setup 0x844739c..3bc sets each of 3 control values to 0x10000
  * (fraction 1.0). 0x8442e94 case 0 copies max power to C+0x74;
  * cases 1/2 interpolate the highest strictly increasing MHz bin,
  * yielding 100*(states-1), above the <=100 min-duty clamp. */
 le32(region_c+0x74,max_power);
 le32(region_c+0x78,100*(p->states-1));
 le32(region_c+0x7c,100*(p->states-1));
 return 0;
}
int agx21_copy_region_c_idleoff(u8 *region_c,size_t region_c_size,
 const u8 *firmware,size_t firmware_size)
{
 unsigned long c=(unsigned long)region_c,f=(unsigned long)firmware;
 if(!region_c||!firmware||region_c_size<AGX21_REGION_C_SIZE||
    firmware_size<6432||c>~0UL-region_c_size||f>~0UL-firmware_size||
    (c<f+firmware_size&&f<c+region_c_size))return -1;
 memcpy(region_c+0x8c,firmware+6376,56);
 return 0;
}
int agx21_write_j171_power_request_core(u8 *power,size_t power_size,
 const u8 *firmware,size_t firmware_size)
{
 unsigned long p=(unsigned long)power,f=(unsigned long)firmware;
 if(!power||!firmware||power_size<236||firmware_size<4772||
    p>~0UL-power_size||f>~0UL-firmware_size||
    (p<f+firmware_size&&f<p+power_size))return -1;
 /* Initial no-setter publisher 0x845ebac: firmware +4832/+4836 are
  * zero, so +168/+172 take the +4764/+4768 fallbacks. +232 is a
  * literal one. Do not fill the rest from an incomplete snapshot. */
 le32(power+168,rd32(firmware+4764));
 le32(power+172,rd32(firmware+4768));
 le32(power+232,1);
 return 0;
}
int agx21_copy_j171_power_request_policy(u8 *power,size_t power_size,
 const u8 *firmware,size_t firmware_size,const u8 *hwa,size_t hwa_size)
{
 unsigned long p=(unsigned long)power,f=(unsigned long)firmware,
               a=(unsigned long)hwa;
 u32 v;
 if(!power||!firmware||!hwa||power_size<AGX21_POWER_REQUESTS_SIZE||
    firmware_size<5560||hwa_size<1824||p>~0UL-power_size||
    f>~0UL-firmware_size||a>~0UL-hwa_size||
    (p<f+firmware_size&&f<p+power_size)||
    (p<a+hwa_size&&a<p+power_size))return -1;
 /* Native 0x845ebac: +12..+35 and the +36 zone array are inside
  * if (*(firmware+6432)); J171's initial gate is clear. Do not write
  * those fields on this path. Preserve all other untouched bytes. */
 power[0x1c4]=0;
 v=rd32(firmware+4832);
 le32(power+168,v?v:rd32(firmware+4764));
 v=rd32(firmware+4836);
 le32(power+172,v?v:rd32(firmware+4768));
 le32(power+176,rd32(firmware+(rd32(firmware+4844)?4840:4784)));
 v=rd32(firmware+4848);
 le32(power+180,v?v:rd32(firmware+4776));
 v=rd32(firmware+4852);
 le32(power+184,(v&0x7fffffffU)?v:rd32(firmware+4800));
 v=rd32(firmware+4856);
 le32(power+188,(v&0x7fffffffU)?v:rd32(firmware+4804));
 le32(power+192,rd32(firmware+4860));
 le32(power+196,rd32(firmware+4864));
 le32(power+200,rd32(firmware+4832)!=0);
 le32(power+208,rd32(firmware+5460)?rd32(firmware+5460):
                              rd32(firmware+5420));
 le32(power+212,rd32(hwa+1820));
 le32(power+216,rd32(hwa+1804));
 le32(power+220,rd32(firmware+4860));
 le32(power+224,rd32(firmware+4864));
 le32(power+232,1);
 le32(power+332,0);
 memcpy(power+348,firmware+5480,64);
 memcpy(power+336,firmware+5556,4);
 memcpy(power+340,firmware+5544,8);
 memcpy(power+412,firmware+5552,4);
 return 0;
}
int agx21_power_request_sensor_update(u8 *power,size_t power_size,
 const u8 *hwa,size_t hwa_size,u32 group,u32 sensor_index,
 u32 clvr_ce_index,int clear_status)
{
 unsigned long p=(unsigned long)power,a=(unsigned long)hwa;
 u32 bit,mask,old;
 unsigned int field;
 if(!power||!hwa||power_size<AGX21_POWER_REQUESTS_SIZE||
    hwa_size<4720||group>1||sensor_index>=32||
    (clear_status!=0&&clear_status!=1)||
    p>~0UL-power_size||a>~0UL-hwa_size||
    (p<a+hwa_size&&a<p+power_size))return -1;
 bit=1U<<sensor_index;
 mask=rd32(hwa+(group?4716:4712));
 if(!(mask&bit))return -1;
 field=120+32*group+4*sensor_index;
 old=rd32(power+(group?112:108));
 le32(power+field,clear_status?0:clvr_ce_index);
 le32(power+(group?112:108),clear_status?old&~bit:old|bit);
 return 0;
}
int agx21_g11_variant(u32 core_id,enum agx21_g11_variant *out)
{
 enum agx21_g11_variant v;
 /* 0x8469e30 identity decoder + concrete G11 match tuples (6,1)/(6,3).
  * Do not accept other family bytes merely because the revision matches. */
 if(!out||(core_id>>24)!=2||((core_id>>16)&255))return -1;
 if(!(core_id&0xff00))v=AGX21_G11_A0;
 else if((core_id&0xff00)==0x1000)v=AGX21_G11_B0;
 else return -1;
 *out=v;return 0;
}
int agx21_write_native_iomaps(u8 *hwb,size_t size,u32 core_id,
 u64 sgx_pa,u64 fender_pa,u64 sw_interrupt_pa)
{
 static const u8 rw[31]={1,0,1,1,1,0,1,0,1,1,1,1,0,1,1,1,1,1};
 u64 phys[31]={0};u32 length[31]={0};enum agx21_g11_variant variant;
 unsigned int i;unsigned long p=(unsigned long)hwb;
 if(!hwb||size<AGX21_HWDATA_SIZE||p>~0UL-size||
    agx21_g11_variant(core_id,&variant)||!sgx_pa||!fender_pa||
    !sw_interrupt_pa||((sgx_pa|fender_pa)&0x3fff)||
    (sw_interrupt_pa&7)||sgx_pa>=(1ULL<<40)-0x20000||
    fender_pa>=(1ULL<<40)-0x5000||sw_interrupt_pa>=(1ULL<<40))return -1;
 phys[0]=fender_pa;length[0]=0x5000;
 phys[1]=0x20e101000ULL;length[1]=1;
 phys[2]=sw_interrupt_pa;length[2]=1;
 phys[3]=sgx_pa;length[3]=0x20000;
 phys[7]=0x23b2b0000ULL;length[7]=0x1000;
 phys[8]=0x23bc34000ULL;length[8]=0x1000;
 phys[9]=0x204d80000ULL;length[9]=0x5000;
 phys[10]=0x204d71000ULL;length[10]=0x1000;
 if(variant==AGX21_G11_B0){phys[11]=0x200000000ULL;length[11]=0xd5400;}
 phys[12]=0x23b102000ULL;length[12]=0x1000;
 /* Native publisher 0x8444330..0x844435c duplicates a u32 size.
  * In particular +20 is range_size, NOT the high half of a u64 size. */
 memset(hwb+0x640,0,31*0x20);
 for(i=0;i<31;i++){
  u8 *o=hwb+0x640+i*0x20;
  le64(o,phys[i]);le32(o+16,length[i]);le32(o+20,length[i]);le32(o+24,rw[i]);
 }
 return 0;
}
