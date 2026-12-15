// V3 experimental: preserve native mixed audio and add only a matched Test B delta.
// No changes to game state, native synthesis, FIFO, or the validated DSP kernel.
#pragma once
#include "gs_boundary_audio.h"
#include <limits>

namespace gs_boundary_live {
using namespace gs_boundary;
constexpr unsigned packet=800, delay_packets=4, history_size=16384;
struct Sample { Frame raw, delta; };
struct Fit { double score=-1, gain_l=0, gain_r=0, corr_l=0, corr_r=0; std::int64_t start=-1; };
using Packet=std::array<std::uint16_t,packet*2>;
struct Live {
    Stream raw, repaired; // identical clock and sinc kernel, no independent output fallback
    Block pending_raw{}, pending_fixed{};
    bool have=false; int last=-1;
    std::array<Sample,history_size> history{};
    std::int64_t end=0, expected=-1;
    std::deque<Packet> native;
    Packet out{};
    Frame previous_delta{};
    bool was_matched=false;
    std::uint64_t captures=0,boundaries=0,discontinuities=0,calls=0,matched=0,unmatched=0,priming=0,limited=0,corrected_frames=0;
    std::uint64_t corrected_l=0,corrected_r=0;
    double peak_delta=0;
    std::FILE* log=nullptr;
    explicit Live(bool logging=false){
        if(logging){
#ifdef _MSC_VER
            char* p=nullptr;std::size_t n=0;_dupenv_s(&p,&n,"VBAM_GS_BOUNDARY_LOG");if(p&&*p)fopen_s(&log,p,"wb");std::free(p);
#else
            const char* p=std::getenv("VBAM_GS_BOUNDARY_LOG");if(p&&*p)log=std::fopen(p,"wb");
#endif
            if(log)std::fputs("captures,boundaries,discontinuities,calls,matched,unmatched,priming,limited,corrected_frames,corrected_l,corrected_r,peak_delta,offset,corr_l,corr_r,gain_l,gain_r\n",log);
        }
    }
    ~Live(){report({});if(log)std::fclose(log);}
    void report(Fit f){if(log){std::fprintf(log,"%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%llu,%.3f,%lld,%.5f,%.5f,%.5f,%.5f\n",
        (unsigned long long)captures,(unsigned long long)boundaries,(unsigned long long)discontinuities,(unsigned long long)calls,(unsigned long long)matched,(unsigned long long)unmatched,(unsigned long long)priming,(unsigned long long)limited,(unsigned long long)corrected_frames,(unsigned long long)corrected_l,(unsigned long long)corrected_r,peak_delta,(long long)(f.start<0?-1:end-f.start),f.corr_l,f.corr_r,f.gain_l,f.gain_r);std::fflush(log);}}
    void clear_capture(){raw.clear();repaired.clear();have=false;last=-1;end=0;expected=-1;++discontinuities;}
    void reset(){clear_capture();native.clear();previous_delta={};was_matched=false;}
    void push(Block b,int dst){
        if(dst<0)return;
        if(have&&dst!=(last+1)%3)clear_capture();
        ++captures;
        if(have){
            Block next=b;
            correct(pending_fixed,next);++boundaries;
            raw.queue.insert(raw.queue.end(),pending_raw.begin(),pending_raw.end());
            repaired.queue.insert(repaired.queue.end(),pending_fixed.begin(),pending_fixed.end());
            while(raw.ready(1,false)&&repaired.ready(1,false)){
                const auto a=raw.next(),c=repaired.next();
                history[std::size_t(end)%history_size]={a,{c.l-a.l,c.r-a.r}};++end;
            }
            pending_fixed=next;
        }else pending_fixed=b;
        pending_raw=b;have=true;last=dst;
    }
    const Sample& at(std::int64_t i)const{return history[std::size_t(i)%history_size];}
    std::int64_t begin()const{return std::max<std::int64_t>(0,end-history_size);}
    struct Moments {double sum=0,sq=0;};
    struct Reference {std::array<Frame,packet> frames{};Moments l,r;unsigned count=0;};
    static Reference reference(const Packet& p,unsigned stride){Reference r;
        for(unsigned i=0;i<packet;i+=stride){auto& f=r.frames[i];f={double(signed16(p[2*i])),double(signed16(p[2*i+1]))};r.l.sum+=f.l;r.l.sq+=f.l*f.l;r.r.sum+=f.r;r.r.sq+=f.r*f.r;++r.count;}return r;}
    static void channel(double n,Moments x,Moments y,double xy,double& corr,double& gain){
        const double vx=x.sq-x.sum*x.sum/n,vy=y.sq-y.sum*y.sum/n,cov=xy-x.sum*y.sum/n;
        if(vx<n*64||vy<n*64||cov<=0)return;
        corr=cov/std::sqrt(vx*vy);gain=cov/vx;
        if(gain<.015||gain>8){corr=0;gain=0;}
    }
    Fit evaluate(const Reference& r,std::int64_t start,unsigned stride)const{
        Fit f;f.start=start;Moments x,y;double xy=0,yy=0;
        for(unsigned i=0;i<packet;i+=stride){const auto a=at(start+i).raw;const auto b=r.frames[i];x.sum+=a.l;x.sq+=a.l*a.l;y.sum+=a.r;y.sq+=a.r*a.r;xy+=a.l*b.l;yy+=a.r*b.r;}
        channel(r.count,x,r.l,xy,f.corr_l,f.gain_l);channel(r.count,y,r.r,yy,f.corr_r,f.gain_r);
        // Require at least one strongly correlated channel, penalize inconsistent stereo.
        f.score=std::max(f.corr_l,f.corr_r)*.75+std::min(f.corr_l,f.corr_r)*.25;
        return f;
    }
    static bool usable(const Fit& f){return std::max(f.corr_l,f.corr_r)>=.88 && f.score>=.66;}
    Fit match(const Packet& p){
        if(end-begin()<packet)return {};
        auto low=begin(),high=end-packet;
        auto coarse=reference(p,16), fine=reference(p,2);
        Fit best;
        // Once locked, track the native clock and permit small phase drift only.
        if(expected>=low&&expected<=high){
            for(auto k=std::max(low,expected-8);k<=std::min(high,expected+8);++k){auto f=evaluate(fine,k,2);if(f.score>best.score)best=f;}
            if(usable(best))return best;
        }
        // Acquisition is bounded and uses independent full-resolution confirmation.
        // Keep top peaks; reject genuinely ambiguous distant matches.
        std::array<Fit,12> peaks{};
        for(auto k=std::max(low,high-10000);k<=high;++k){auto f=evaluate(coarse,k,16);if(f.score<.60)continue;
            bool same=false;for(auto& q:peaks)if(q.start>=0&&std::abs(q.start-k)<=8){if(f.score>q.score)q=f;same=true;break;}
            if(!same){auto it=std::min_element(peaks.begin(),peaks.end(),[](const Fit& a,const Fit& b){return a.score<b.score;});if(f.score>it->score)*it=f;}}
        best={};Fit alternate;
        for(const auto& q:peaks){if(q.start<0)continue;Fit local;
            for(auto k=std::max(low,q.start-2);k<=std::min(high,q.start+2);++k){auto f=evaluate(fine,k,2);if(f.score>local.score)local=f;}
            if(local.score>best.score){if(best.start>=0&&std::abs(local.start-best.start)>20)alternate=best;best=local;}
            else if(std::abs(local.start-best.start)>20&&local.score>alternate.score)alternate=local;
        }
        if(!usable(best)||(alternate.start>=0&&alternate.score>best.score-.012))return {};
        return best;
    }
    static double headroom(double native,double delta){return std::max(-32768.0-native,std::min(32767.0-native,delta));}
    const Packet& process(const Packet& p,bool allow=true){
        ++calls;native.push_back(p);
        if(native.size()<=delay_packets){out.fill(0);++priming;return out;}
        out=native.front();native.pop_front();
        Fit f=allow?match(out):Fit{};bool ok=usable(f);
        if(ok)++matched;else ++unmatched;
        const bool contiguous=ok&&was_matched&&expected>=0&&std::abs(f.start-expected)<=2;
        const auto prior=previous_delta;
        for(unsigned i=0;i<packet;++i){Frame d{};
            if(ok){const auto s=at(f.start+i).delta;if(f.corr_l>=.88)d.l=s.l*f.gain_l;if(f.corr_r>=.88)d.r=s.r*f.gain_r;}
            // Fade only the correction residual at loss/acquisition, never switch native streams.
            if(!contiguous&&i<32){const double w=.5-.5*std::cos(pi*(i+1)/32.0);d.l=prior.l*(1-w)+d.l*w;d.r=prior.r*(1-w)+d.r*w;}
            const double l=signed16(out[2*i]),r=signed16(out[2*i+1]);
            double dl=headroom(l,d.l),dr=headroom(r,d.r);if(dl!=d.l||dr!=d.r)++limited;
            peak_delta=std::max(peak_delta,std::max(std::abs(dl),std::abs(dr)));
            const auto ql=Stream::quantize(l+dl),qr=Stream::quantize(r+dr);
            if(ql!=l)++corrected_l;
            if(qr!=r)++corrected_r;
            if(ql!=l||qr!=r)++corrected_frames;
            out[2*i]=static_cast<std::uint16_t>(ql);out[2*i+1]=static_cast<std::uint16_t>(qr);previous_delta={dl,dr};
        }
        was_matched=ok;expected=ok?f.start+packet:-1;
        if(calls%60==0)report(f);
        return out;
    }
};
inline Live& live(){static Live v(true);return v;}
inline void reset(){if(enabled()){std::lock_guard<std::mutex> guard(mutex());live().reset();}}
inline void capture(U32 addr,U32 dst,U32 rem,U32 a,U32 b,U32 r3,U32 r8,U32 lr,const unsigned char* iw,const unsigned char* rom){
    if(!enabled()||!iw||addr!=0x03006fc0u||rem!=176u||r3!=3168u||r8!=0xff00ff00u||lr!=0x80008000u||destination(dst)<0)return;
    const auto p=iw+0x6fc0;if(read32(p)!=a||read32(p+4)!=b||!signature(rom))return;
    std::lock_guard<std::mutex> guard(mutex());live().push(decode(p),destination(dst));
}
inline std::uint16_t* output(std::uint16_t* in,int bytes,long rate,double gain,int channels,const unsigned char* rom){
    if(!enabled()||!depth()||!in||bytes!=packet*4||rate!=48000||!signature(rom))return in;
    std::lock_guard<std::mutex> guard(mutex());auto& v=live();
    if(gain<=0){v.native.clear();v.previous_delta={};v.was_matched=false;v.expected=-1;return in;}
    Packet p;std::memcpy(p.data(),in,bytes);
    const auto& o=v.process(p,(channels&0x300)==0x300);
    return const_cast<std::uint16_t*>(o.data());
}
} // namespace gs_boundary_live
