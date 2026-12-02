/* SPDX-License-Identifier: GPL-2.0-only OR MIT */
#include "agx_21b91_init.h"
#include "agx_21b91_hwdata.h"

static int valid_buffer(const struct agx21_init_buffer *b, size_t minimum, int firmware_mapped)
{
 unsigned long cpu;
 if (!b->cpu || b->size < minimum ||
     (firmware_mapped && (!b->firmware_va || (b->firmware_va & 3) ||
      b->firmware_va > (~(u64)0) - b->size)))
  return 0;
 cpu = (unsigned long)b->cpu;
 return cpu <= (~0UL) - b->size;
}

static int bind_init_graph(const struct agx21_init_graph *g, int sparse_test)
{
 const struct agx21_init_buffer *buffers[7];
 static const size_t sizes[7] = { AGX21_INIT_SIZE, AGX21_REGION_B_SIZE,
  AGX21_REGION_C_SIZE, AGX21_STARTUP_SIZE, AGX21_AUX_SIZE,
  AGX21_POWER_REQUESTS_SIZE, AGX21_HWDATA_A_SIZE };
 u8 checked_b[AGX21_REGION_B_SIZE], init[AGX21_INIT_SIZE], mmu[AGX21_MMU_SIZE];
 unsigned int i, j;
 if (!g) return -1;
 buffers[0]=&g->init; buffers[1]=&g->region_b; buffers[2]=&g->region_c;
 buffers[3]=&g->startup; buffers[4]=&g->auxiliary; buffers[5]=&g->power;
 buffers[6]=&g->hardware_a;
 if (!sparse_test && g->hardware_a_policy_ready != 1) return -1;
 if (!sparse_test && (!g->power_firmware_source || g->power_firmware_source_size<6432 ||
     (unsigned long)g->power_firmware_source >
       ~0UL-g->power_firmware_source_size)) return -1;
 if (!sparse_test && ((unsigned long)g > ~0UL- sizeof(*g) ||
     ((unsigned long)g->power_firmware_source < (unsigned long)g+sizeof(*g) &&
      (unsigned long)g < (unsigned long)g->power_firmware_source+
                          g->power_firmware_source_size))) return -1;
 for (i=0;i<7;i++) {
  unsigned long graph_cpu=(unsigned long)g, out_cpu=(unsigned long)buffers[i]->cpu;
  if (!valid_buffer(buffers[i],sizes[i],i != 0)) return -1;
  if (graph_cpu > (~0UL)-sizeof(*g) ||
      (graph_cpu < out_cpu+buffers[i]->size && out_cpu < graph_cpu+sizeof(*g)))
   return -1;
  for (j=0;j<i;j++) {
   unsigned long a=(unsigned long)buffers[i]->cpu, b=(unsigned long)buffers[j]->cpu;
   u64 av=buffers[i]->firmware_va, bv=buffers[j]->firmware_va;
   if ((a < b+buffers[j]->size && b < a+buffers[i]->size) ||
       (i && j && av < bv+buffers[j]->size && bv < av+buffers[i]->size)) return -1;
  }
 }
 for (i=0;!sparse_test && i<7;i++) {
  unsigned long src=(unsigned long)g->power_firmware_source;
  unsigned long dst=(unsigned long)buffers[i]->cpu;
  if (src<dst+buffers[i]->size && dst<src+g->power_firmware_source_size)
   return -1;
 }
 /* Validate the complete binding transaction before changing caller bytes.
  * checked_b is only scratch: never copy its unspecified bytes to Region B.
  */
 if (g->descriptor_table_pa >= (1ULL << 44)-0x4000 ||
     !g->host_generations_va || !g->catalogues_va ||
     ((g->host_generations_va | g->catalogues_va) & 3) ||
     g->host_generations_va == g->catalogues_va ||
     g->host_generations_va == g->region_b_pointers.firmware_generations_va ||
     !g->native_boot_buffer_pa || (g->native_boot_buffer_pa & 0x3fff) ||
     g->native_boot_buffer_pa >= (1ULL << 44) ||
     agx21_write_region_b_bindings(checked_b,sizeof(checked_b),&g->region_b_pointers) ||
     agx21_write_mmu_format(mmu,sizeof(mmu)) ||
     agx21_write_init_fields(init,sizeof(init),g->region_b.firmware_va,
      g->region_c.firmware_va,mmu,sizeof(mmu),g->descriptor_table_pa,
      g->descriptor_count,g->startup.firmware_va) ||
     agx21_write_init_aux_fields(init,sizeof(init),g->auxiliary.firmware_va,
      g->power.firmware_va)) return -1;
 for (i=0;i<13;i++) {
  const struct agx21_input_binding *ch=&g->inputs[i];
  if (agx21_write_channel(checked_b,AGX21_CHANNEL_SIZE,ch->consumer_va,
       ch->prefetch_va,ch->producer_va,ch->ring_va)) return -1;
 }
 if (agx21_write_outbound_channel(checked_b,0x10,g->event_state_va,g->event_ring_va) ||
     !g->mapping_state_va || !g->mapping_ring_va ||
     ((g->mapping_state_va | g->mapping_ring_va) & 3) ||
     g->mapping_state_va == g->mapping_ring_va) return -1;
 {
  const struct agx21_output_binding *outputs[]={&g->logging,&g->trace,&g->statistics};
  for (i=0;i<3;i++)
   if (agx21_write_outbound_channel(checked_b,0x10,outputs[i]->state_va,
        outputs[i]->ring_va)) return -1;
 }
 /* Only validated writes below. Preserve native policy, status and unknown
  * fields. The caller may not concurrently mutate this graph or its buffers.
  */
 /* Power policy is copied from the caller's initialized firmware snapshot,
  * not synthesized from the zeroed DMA reservation. This is on the actual
  * protocol_open -> bind_init_graph path, still gated by full policy readiness.
  * Native callback mutations must be applied by the producer beforehand. */
 if (!sparse_test && (agx21_copy_j171_power_request_policy(g->power.cpu,g->power.size,
      g->power_firmware_source,g->power_firmware_source_size,
      g->hardware_a.cpu,g->hardware_a.size) ||
      agx21_copy_region_c_idleoff(g->region_c.cpu,g->region_c.size,
      g->power_firmware_source,g->power_firmware_source_size))) return -1;
 /* These publisher copies share the same post-override firmware object.
  * Do not substitute the separate G11P accelerator pointer. They are
  * sparse HWA families; they do not establish full policy readiness. */
 if (!sparse_test && (agx21_copy_native_accelerator_tables(g->hardware_a.cpu,
      g->hardware_a.size,g->power_firmware_source,
      g->power_firmware_source_size) ||
     agx21_copy_native_sochot_prefix(g->hardware_a.cpu,
      g->hardware_a.size,g->power_firmware_source,
      g->power_firmware_source_size) ||
     agx21_copy_native_accelerator_policy(g->hardware_a.cpu,
      g->hardware_a.size,g->power_firmware_source,
      g->power_firmware_source_size))) return -1;
 if (agx21_prepare_region_c_mirror(g->region_c.cpu,g->region_c.size,
      g->hardware_a.cpu,g->hardware_a.size)) return -1;
 agx21_write_init_fields(g->init.cpu,g->init.size,g->region_b.firmware_va,
  g->region_c.firmware_va,mmu,sizeof(mmu),g->descriptor_table_pa,
  g->descriptor_count,g->startup.firmware_va);
 agx21_write_init_aux_fields(g->init.cpu,g->init.size,g->auxiliary.firmware_va,
  g->power.firmware_va);
 agx21_write_region_b_bindings(g->region_b.cpu,g->region_b.size,&g->region_b_pointers);
 agx21_write_context_fields(g->region_c.cpu,g->region_c.size,
  g->host_generations_va,g->catalogues_va,g->context_masks);
 agx21_patch_aux_scheduler(g->auxiliary.cpu,g->auxiliary.size);
 for (i=0;i<13;i++) {
  const struct agx21_input_binding *ch=&g->inputs[i];
  agx21_write_channel(g->region_b.cpu+0x18+i*0x20,AGX21_CHANNEL_SIZE,
   ch->consumer_va,ch->prefetch_va,ch->producer_va,ch->ring_va);
 }
 agx21_write_outbound_channel(g->region_b.cpu+0x1b8,0x10,
  g->event_state_va,g->event_ring_va);
 {
  const struct agx21_output_binding *outputs[]={&g->logging,&g->trace,&g->statistics};
  for (i=0;i<3;i++)
   agx21_write_outbound_channel(g->region_b.cpu+0x1c8+0x10*i,0x10,
    outputs[i]->state_va,outputs[i]->ring_va);
 }
 for (i=0;i<8;i++) {
  g->auxiliary.cpu[0x4560+i]=(u8)(g->mapping_state_va>>(8*i));
  g->auxiliary.cpu[0x4568+i]=(u8)(g->mapping_ring_va>>(8*i));
 }
 /* Native publisher 0xfffffff008460870 at 0x8460e0c and 0x8460ef0. */
 {
  u64 magic=0x0c07a32e038a0490ULL;
  for (i=0;i<8;i++) {
   g->init.cpu[i]=(u8)(magic>>(8*i));
   g->init.cpu[8+i]=(u8)(g->native_boot_buffer_pa>>(8*i));
  }
 }
 return 0;
}
int agx21_bind_init_graph(const struct agx21_init_graph *g)
{
 return bind_init_graph(g,0);
}
int agx21_bind_sparse_test_graph(const struct agx21_init_graph *g)
{
 if (!g || g->hardware_a_policy_ready || g->power_firmware_source) return -1;
 return bind_init_graph(g,1);
}
