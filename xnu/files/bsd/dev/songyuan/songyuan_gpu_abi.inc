/* AnnibaleGPU C ABI: one serialized context, no advertised preemption or IRQs.
 * Included beside the backend so completion reads the actual GPU scratch fence.
 * Service remains gated off until CP submission and return have been verified.
 */
uint32_t gpu_va, gpu_log;
bool adreno8_step_service(void) { return false; }
bool annibale_gpu_ready(void) { return gen8_kept && !gen8_faults; }
bool annibale_gpu_accepting(void) { return gen8_kept; }
bool annibale_gpu_parameter(uint32_t p, uint64_t *v) {
 return v && annibale_gpu_ready() && hakios_gen8_parameter(p,v);
}
uint64_t annibale_gpu_address(uint64_t n,uint32_t *refusal) {
 if (!refusal) return 0;
 if (!annibale_gpu_ready()) { *refusal=1; return 0; }
 uint64_t a=hakios_gen8_address(n); *refusal=a?0:2; return a;
}
void annibale_gpu_address_free(uint64_t a,uint64_t n) { hakios_gen8_address_free(a,n); }
void annibale_gpu_space(uint64_t *used,uint32_t *live,uint64_t *largest,unsigned *holes,
 unsigned *most,uint64_t *lost,uint32_t *refused) {
 hakios_gen8_space(used,live,largest,holes,most,lost,refused);
}
bool annibale_gpu_map(uint64_t a,uint64_t p,bool ro) {
 return annibale_gpu_ready() && hakios_gen8_map(a,p,ro);
}
bool annibale_gpu_mapped(void) {
 return annibale_gpu_ready() && smmu_tlb_sync(&gpu_smmu,false);
}
bool annibale_gpu_unmap(uint64_t a,uint64_t n) { return hakios_gen8_unmap(a,n); }
void annibale_gpu_to_memory(void *p,uint64_t n) { hakios_gen8_to_memory(p,n); }
int32_t annibale_gpu_context_acquire(uint32_t priority) {
 return priority==0 && annibale_gpu_ready()?0:-1;
}
void annibale_gpu_context_release(int32_t slot) { (void)slot; }
bool annibale_gpu_context_healthy(int32_t slot) { return slot<=0 && annibale_gpu_ready(); }
uint32_t annibale_gpu_context_faults(int32_t slot) { (void)slot; return gen8_faults; }
uint32_t annibale_gpu_submit_slot(int32_t slot,const uint64_t *a,const uint32_t *w,uint32_t n) {
 return slot<=0 && annibale_gpu_ready()?hakios_gen8_submit(a,w,n):0;
}
uint32_t annibale_gpu_submit(const uint64_t *a,const uint32_t *w,uint32_t n) {
 return annibale_gpu_submit_slot(0,a,w,n);
}
bool annibale_gpu_done(uint32_t fence) { return annibale_gpu_ready() && hakios_gen8_done(fence); }
uint32_t annibale_gpu_irqs(void) { return 0; }
void annibale_gpu_pause(uint32_t seen,uint32_t poll_us,uint32_t longest_us) {
 (void)seen; delay(MIN(poll_us,longest_us));
}
uint32_t annibale_gpu_retired(void) {
 if (!gen8_kept || !gpu_bufs[2].va) return 0;
 volatile uint32_t *mem=(volatile uint32_t *)(gpu_bufs[2].va+GEN8_MEMPTRS_OFF);
 g8_cache_sync((vm_offset_t)mem,16); return mem[1];
}
uint32_t annibale_gpu_retired_for(uint32_t fence) { (void)fence; return annibale_gpu_retired(); }
bool annibale_gpu_progress(uint64_t *signature) {
 if (!signature || !annibale_gpu_ready()) return false;
 *signature=((uint64_t)gr(G8_CP_RB_RPTR)<<32)|annibale_gpu_retired(); return true;
}
uint32_t annibale_gpu_last(void) { return hakios_gen8_last(); }
uint32_t annibale_gpu_last_for(int32_t slot) { return slot<=0?hakios_gen8_last():0; }
uint32_t annibale_gpu_depth_target(int32_t slot,uint32_t depth) {
 uint32_t last=annibale_gpu_last_for(slot); return depth && last>=depth?last-depth+1:0;
}
void annibale_gpu_speed(uint32_t *mhz,uint32_t *changes) { *mhz=hakios_gen8_core_mhz(); *changes=gen8_dcvs_changes; }
void annibale_gpu_speed_idle(void) { }
void annibale_gpu_worked(uint64_t *us,uint32_t *submissions,uint32_t by[7]) {
 if (annibale_gpu_ready()) hakios_gen8_worked(us,submissions,by);
 else { *us=0; *submissions=0; bzero(by,7*sizeof(*by)); }
}
void annibale_gpu_report(const char *why) { hakios_gen8_report(why); }
bool annibale_gpu_recover(void) { return false; } /* recovery not yet verified */
void annibale_gpu_stop(void) { if (gen8_kept) (void)songyuan_gpu_service_stop(); }
