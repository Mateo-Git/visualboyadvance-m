// Experimental AGFE-specific live PCM reconstruction. Original mode is the default.
// Original CPU, sequencer, unsupported voice generation, DMA and reverb remain in use.
#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
namespace gs_hybrid {
using u32=std::uint32_t;
constexpr unsigned N=528, taps=32, phases=128;
constexpr u32 mixaddr=0x03006fc0u;
constexpr double pi=3.14159265358979323846;
inline u32 get32(const unsigned char* p) { return u32(p[0])|(u32(p[1])<<8)|(u32(p[2])<<16)|(u32(p[3])<<24); }
inline void put32(unsigned char* p,u32 x) { for(unsigned k=0;k<4;k++)p[k]=static_cast<unsigned char>(x>>(8*k)); }
inline int s16(u32 x) { x&=65535; return x>=32768?int(x)-65536:int(x); }
inline int s8(unsigned x) { return x>=128?int(x)-256:int(x); }
inline u32 pack(int a,int b) { return (u32(a)&65535u)|(u32(b)<<16); }
// Recover independent contributions of a signed packed multiply-add. The
// negative low contribution borrows one from the upper half of the word.
inline std::array<int,2> delta(u32 before,u32 after) { u32 d=after-before; int a=s16(d); return {a,s16((d-u32(a))>>16)}; }
inline bool env_enabled() {
#ifdef _MSC_VER
 char* p=nullptr; std::size_t n=0; _dupenv_s(&p,&n,"VBAM_GS_HYBRID"); bool yes=p&&std::strcmp(p,"1")==0; std::free(p); return yes;
#else
 const char* p=std::getenv("VBAM_GS_HYBRID"); return p&&std::strcmp(p,"1")==0;
#endif
}
inline bool enabled(){static const bool yes=env_enabled();return yes;}
inline bool rom_signature(const unsigned char* p) {
 if(!p||std::memcmp(p+0xac,"AGFE",4)!=0||p[0xbc]!=0)return false;
 std::uint64_t h=14695981039346656037ull;
 for(unsigned i=0xd6c;i<0x1658;i++)h=(h^p[i])*1099511628211ull;
 return h==0xf3685a372c07c965ull;
}
inline const unsigned char* map_ram(u32 a,unsigned n,const unsigned char* iw,const unsigned char* ew) {
 if(iw&&a>=0x03000000u&&a-0x03000000u<=0x8000u-n)return iw+(a-0x03000000u);
 if(ew&&a>=0x02000000u&&a-0x02000000u<=0x40000u-n)return ew+(a-0x02000000u);
 return nullptr;
}
struct Wave {
 const unsigned char* data=nullptr; int length=0,loop=0,pos=0; bool looping=false,fixed=false;
 double frac=0,step=0,g0=0,g1=0;
 bool valid() const {return data&&length>0&&step>0&&step<=64;}
 // Before sample start, zero-pad; for looping samples, wrap forward only.
 int at(long long k) const {
  if(k<0)return 0;
  if(k>=length){ if(!looping)return 0; k=loop+(k-loop)%(length-loop); }
  return s8(data[k]);
 }
 bool active(double q) const {return q>=0&&(looping||q<length);}
 double linear(double q) const { if(!active(q))return 0; auto k=static_cast<long long>(std::floor(q)); double f=q-k; return fixed?at(k):at(k)*(1-f)+at(k+1)*f; }
};
inline Wave make_wave(const unsigned char* rom,const unsigned char* c,u32 type,u32 ptr,u32 remaining,u32 scale,u32 g0,u32 g1){
 Wave w; if(!rom||!c||type>255||g0>143||g1>143||(!g0&&!g1)||!remaining)return w;
 // Only conventional PCM stored directly in the verified 16 MiB ROM.
 // Exclude custom synthesized or special wave types unless native validation passes.
 if(type&~0x08u)return w;
 u32 h=get32(c+36); if(h<0x08000000u||h>0x08ffffefu)return w;
 const unsigned char* p=rom+(h-0x08000000u); u32 len=get32(p+12),loop=get32(p+8);
 if(!len||len>0x1000000u-(h-0x08000000u)-16u||len>0x400000u)return w;
 u32 base=h+16; if(ptr<base||ptr-base>=len||remaining!=len-(ptr-base))return w;
 bool looping=(c[0]&0x10)!=0; if(looping&&loop>=len)return w;
 u32 fraction=get32(c+28); if(fraction>=0x800000u)return w;
 u32 step=get32(c+32)*scale; // actual ARM MUL result, modulo 2^32
 w.data=p+16; w.length=int(len);w.loop=looping?int(loop):0;w.looping=looping;
 w.pos=int(ptr-base);w.fixed=(type&8)!=0;w.frac=w.fixed?0:double(fraction)/8388608.0;
 w.step=w.fixed?1:double(step)/8388608.0;w.g0=g0;w.g1=g1;
 if(!w.valid())return Wave{};
 return w;
}
struct Kernel {
 std::array<float,phases*taps> coeff{};
 explicit Kernel(unsigned band) {
  double fc=double(band)/64.0;
  for(unsigned p=0;p<phases;p++) { double sum=0; for(unsigned j=0;j<taps;j++) {
   double d=int(j)-15-double(p)/phases; double z=pi*fc*d;
   double v=fc*(z==0?1:std::sin(z)/z)*(.42+.5*std::cos(pi*d/16)+.08*std::cos(2*pi*d/16));
   coeff[p*taps+j]=float(v);sum+=v;
  } for(unsigned j=0;j<taps;j++)coeff[p*taps+j]=float(coeff[p*taps+j]/sum); }
 }
};
inline const Kernel& kernel(double step){
 static std::array<std::unique_ptr<Kernel>,65> cache;
 unsigned band=std::max(1u,std::min(64u,unsigned(std::floor(64.0/std::max(1.0,step)))));
 if(!cache[band])cache[band].reset(new Kernel(band));
 return *cache[band];
}
inline double sinc(const Wave& w,double q,const Kernel& k){
 if(!w.active(q))return 0;
 auto n=static_cast<long long>(std::floor(q)); unsigned p=std::min(phases-1,unsigned((q-n)*phases));
 double v=0;for(unsigned j=0;j<taps;j++)v+=w.at(n+int(j)-15)*k.coeff[p*taps+j];return v;
}
struct Match {bool ok=false;double offset=0,g0=0,g1=0,error=1e9;};
inline Match match(const Wave& w,const std::array<int,N>& a,const std::array<int,N>& b){
 Match best;if(!w.valid())return best;
 // Never assume the ROM's phase convention; verify against actual native voice contribution.
 for(double off:{0.0,-w.step,w.step,-1.0,1.0}) {
  double xx=0,xa=0,xb=0,aa=0,bb=0;
  for(unsigned i=0;i<N;i++){double x=w.linear(w.pos+w.frac+off+i*w.step);xx+=x*x;xa+=x*a[i];xb+=x*b[i];aa+=double(a[i])*a[i];bb+=double(b[i])*b[i];}
  if(xx<256||aa+bb<65536)continue;
  double ga=xa/xx,gb=xb/xx;
  // Tolerance permits the original integer envelope/interpolator rounding only.
  if(std::abs(ga-w.g0)>std::max(2.0,w.g0*.12)||std::abs(gb-w.g1)>std::max(2.0,w.g1*.12))continue;
  if(ga<-.5||gb<-.5)continue;
  double err=std::sqrt(std::max(0.0,aa+bb-(xa*xa+xb*xb)/xx)/(aa+bb));
  if(err<best.error){best={err<.09,off,std::max(0.0,ga),std::max(0.0,gb),err};}
 }return best;
}
struct Mixer {
 std::array<u32,N> previous{};
 std::array<double,N> corr0{},corr1{};
 Wave voice{};bool pending=false;unsigned voices=0,accepted_this=0;
 unsigned long long blocks=0,accepted=0,rejected=0,unsupported=0,changed=0,guarded=0;
 const unsigned char* checked_rom=nullptr; bool verified=false;
 std::FILE* log=nullptr;
 Mixer(){
#ifdef _MSC_VER
 char* p=nullptr;std::size_t n=0;_dupenv_s(&p,&n,"VBAM_GS_HYBRID_LOG");if(p&&*p)fopen_s(&log,p,"w");std::free(p);
#else
 const char* p=std::getenv("VBAM_GS_HYBRID_LOG");if(p&&*p)log=std::fopen(p,"w");
#endif
 if(log){std::fprintf(log,"blocks,accepted_voices,rejected_voices,unsupported_voices,modified_frames,guarded_frames\n");std::fflush(log);}
 }
 void report(){if(log){std::fprintf(log,"%llu,%llu,%llu,%llu,%llu,%llu\n",blocks,accepted,rejected,unsupported,changed,guarded);std::fflush(log);}}
 ~Mixer(){report();if(log)std::fclose(log);}
 void reset(){pending=false;voices=accepted_this=0;corr0.fill(0);corr1.fill(0);voice={};}
 bool check(const unsigned char* rom){if(rom!=checked_rom){checked_rom=rom;verified=rom_signature(rom);reset();} else if(voices==0) verified=rom_signature(rom);return verified&&rom&&std::memcmp(rom+0xac,"AGFE",4)==0;}
 void finish_voice(const unsigned char* mix){
  if(!pending)return;
  pending=false;
  if(!voice.valid()){unsupported++;return;}
  std::array<int,N> a{},b{};
  for(unsigned i=0;i<N;i++){auto d=delta(previous[i],get32(mix+4*i));a[i]=d[0];b[i]=d[1];}
  auto m=match(voice,a,b);if(!m.ok){rejected++;return;}
  const auto& k=kernel(voice.step);
  for(unsigned i=0;i<N;i++){
   double q=voice.pos+voice.frac+m.offset+i*voice.step;
   double y=sinc(voice,q,k);
   // Replace the measured native contribution, not the complete mixed output.
   const double edge=std::min(1.0,std::min(double(i),double(N-1-i))/8.0);
   corr0[i]+=edge*(y*m.g0-a[i]);corr1[i]+=edge*(y*m.g1-b[i]);
  }accepted++;accepted_this++;
 }
 void start(const unsigned char* mix,Wave next){
  finish_voice(mix);if(++voices>32){reset();return;}
  for(unsigned i=0;i<N;i++)previous[i]=get32(mix+4*i);
  voice=next;pending=true;
 }
 bool commit(unsigned char* mix){
  finish_voice(mix);blocks++;
  bool any=false;
  if(accepted_this){for(unsigned i=0;i<N;i++){
   u32 old=get32(mix+4*i);int a=s16(old),b=s16(old>>16);
   // Preserve native headroom. Never introduce new converter saturation.
   double x=a+corr0[i],y=b+corr1[i];
   if(std::abs(x)>std::max(16320,std::abs(a))||std::abs(y)>std::max(16320,std::abs(b))||x<-32768||x>32767||y<-32768||y>32767){guarded++;continue;}
   u32 out=pack(int(std::lround(x)),int(std::lround(y)));if(out!=old){put32(mix+4*i,out);changed++;any=true;}
  }}reset();if(blocks%60==0)report();return any;
 }
};
inline Mixer& state(){static Mixer m;return m;}
inline void begin(u32 type,u32 remaining,u32 source,u32 channel,u32 dest,u32 g0,u32 g1,u32 scale,const unsigned char* iw,const unsigned char* ew,const unsigned char* rom){
 if(!enabled()||dest!=mixaddr||!iw)return;
 auto& m=state();if(!m.check(rom))return;
 auto c=map_ram(channel,44,iw,ew);if(!c||type!=c[1]||source!=get32(c+40)||remaining!=get32(c+24)){m.reset();return;}
 m.start(iw+0x6fc0,make_wave(rom,c,type,source,remaining,scale,g0,g1));
}
inline bool end(u32 addr,u32 dst,u32 rem,u32 a,u32 b,u32 r3,u32 r8,u32 lr,unsigned char* iw,const unsigned char* rom){
 if(!enabled()||!iw||addr!=mixaddr||rem!=176u||r3!=3168u||r8!=0xff00ff00u||lr!=0x80008000u||(dst!=0x02003a90u&&dst!=0x02003eb0u&&dst!=0x020042d0u))return false;
 auto& m=state();if(!m.check(rom))return false;
 auto p=iw+0x6fc0;if(get32(p)!=a||get32(p+4)!=b){m.reset();return false;}
 return m.commit(p);
}
} // namespace gs_hybrid
