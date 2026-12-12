/* SHNGROOT v2 read-only window validation. SHA-256 follows FIPS 180-4. */
#ifndef HAKIOS_SHNGROOT_H
#define HAKIOS_SHNGROOT_H
#include <stdint.h>
#include <stddef.h>
static uint32_t sr_rotr(uint32_t x, unsigned n) { return (x >> n) | (x << (32-n)); }
static void sr_sha256(const uint8_t *p, size_t len, uint8_t out[32]) {
 static const uint32_t k[64] = {
	0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b,
	0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01,
	0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7,
	0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc,
	0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152,
	0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
	0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
	0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
	0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819,
	0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08,
	0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f,
	0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
	0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2
};
 uint32_t s[8]={0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
 size_t blocks=(len+9+63)/64;
 for(size_t b=0;b<blocks;b++) {
  uint32_t w[64]; uint8_t buf[64];
  for(unsigned j=0;j<64;j++) { size_t pos=b*64+j; buf[j]=pos<len?p[pos]:pos==len?0x80:0;
   if(pos>=blocks*64-8) buf[j]=(uint8_t)(((uint64_t)len*8) >> ((blocks*64-1-pos)*8)); }
  for(unsigned j=0;j<16;j++) w[j]=((uint32_t)buf[j*4]<<24)|((uint32_t)buf[j*4+1]<<16)|((uint32_t)buf[j*4+2]<<8)|buf[j*4+3];
  for(unsigned j=16;j<64;j++) w[j]=w[j-16]+(sr_rotr(w[j-15],7)^sr_rotr(w[j-15],18)^(w[j-15]>>3))+w[j-7]+(sr_rotr(w[j-2],17)^sr_rotr(w[j-2],19)^(w[j-2]>>10));
  uint32_t a=s[0],c=s[2],d=s[3],e=s[4],f=s[5],g=s[6],v=s[7],bb=s[1];
  for(unsigned j=0;j<64;j++) { uint32_t t=v+(sr_rotr(e,6)^sr_rotr(e,11)^sr_rotr(e,25))+((e&f)^(~e&g))+k[j]+w[j]; uint32_t u=(sr_rotr(a,2)^sr_rotr(a,13)^sr_rotr(a,22))+((a&bb)^(a&c)^(bb&c)); v=g;g=f;f=e;e=d+t;d=c;c=bb;bb=a;a=t+u; }
  s[0]+=a;s[1]+=bb;s[2]+=c;s[3]+=d;s[4]+=e;s[5]+=f;s[6]+=g;s[7]+=v;
 }
 for(unsigned j=0;j<32;j++) out[j]=(uint8_t)(s[j/4]>>(24-8*(j%4)));
}
static uint32_t sr_u32(const uint8_t *p) { return p[0]|((uint32_t)p[1]<<8)|((uint32_t)p[2]<<16)|((uint32_t)p[3]<<24); }
static uint64_t sr_u64(const uint8_t *p) { return sr_u32(p)|((uint64_t)sr_u32(p+4)<<32); }
struct sr_window { uint64_t offset, size; };
/* Validate every entry before publishing either window. Objects stay private. */
static int sr_parse(const uint8_t p[4096], uint64_t capacity, struct sr_window out[2]) {
 uint8_t hash[32]; unsigned found=0; uint64_t offsets[8],sizes[8];
 const char magic[8]={'S','H','N','G','R','O','O','T'};
 for(unsigned i=0;i<8;i++) if(p[i]!=(uint8_t)magic[i]) return 0;
 if(sr_u32(p+8)!=2 || sr_u32(p+12)!=4) return 0;
 uint64_t total=sr_u64(p+16); if(total<1048576 || total>capacity) return 0;
 sr_sha256(p,4064,hash); for(unsigned i=0;i<32;i++) if(hash[i]!=p[4064+i]) return 0;
 for(unsigned i=0;i<sr_u32(p+12);i++) {
  const uint8_t *e=p+24+128*i; unsigned end=0; while(end<32 && e[end]) end++;
  if(end==0 || end==32) return 0;
  for(unsigned j=0;j<i;j++) { const uint8_t *other=p+24+128*j; unsigned n=0; while(n<32 && e[n]==other[n] && e[n]) n++; if(n<32 && e[n]==other[n]) return 0; }
  uint64_t off=sr_u64(e+32),size=sr_u64(e+40); uint32_t bs=sr_u32(e+48),flags=sr_u32(e+52);
  if(off<1048576 || (off&1048575) || !size || off>total || size>total-off) return 0;
  if(!((flags==1 && bs==512 && !(size&511)) || (flags==3 && bs==4096))) return 0;
  for(unsigned j=0;j<i;j++) if(off<offsets[j]+sizes[j] && offsets[j]<off+size) return 0;
  offsets[i]=off;sizes[i]=size;
  int n=(end==2 && e[0]=='O' && e[1]=='S')?0:(end==8 && e[0]=='S' && e[1]=='y' && e[2]=='s' && e[3]=='t' && e[4]=='e' && e[5]=='m' && e[6]=='O' && e[7]=='S')?1:-1;
  if(n<0) {
   const char *name=end==8?"OS.vroot":end==14?"SystemOS.vroot":NULL;
   if(!name || flags!=3) return 0;
   for(unsigned j=0;j<=end;j++) if(e[j]!=(uint8_t)name[j]) return 0;
  }
  if(n>=0) { if(size<4096 || flags!=1 || (found&(1u<<n))) return 0;out[n].offset=off;out[n].size=size;found|=1u<<n; }
 }
 return found==3;
}
#endif
