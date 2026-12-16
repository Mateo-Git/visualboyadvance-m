// Golden Sun TLA (AGFE rev 0) production V7 (V6 audio): provenance-checked FIFO PCM
// replacement. The validated Test B arithmetic and Kaiser table are unchanged.
// No game RAM, FIFO bytes, game timing, synthesis, reverb, or ROM are modified.
#pragma once
#include "gs_boundary_audio.h"
#include <limits>

namespace gs_boundary_pcm {
using namespace gs_boundary;
constexpr unsigned packet=800, delay_packets=4, ramp=64;
constexpr U32 base_addr=0x02003a90u, bank_bytes=3168, slot_bytes=1056;
inline bool& active_flag(){static bool b=false;return b;}
inline bool active(){return active_flag();}
inline bool mixer_address(U32 a){return a>=base_addr&&a<base_addr+2*bank_bytes;}
inline unsigned slot(U32 a){return ((a-base_addr)%bank_bytes)/slot_bytes;}
inline unsigned offset(U32 a){return (a-base_addr)%slot_bytes;}
inline unsigned bank(U32 a){return (a-base_addr)/bank_bytes;}
inline int byte_signed(unsigned b){return b<128?int(b):int(b)-256;}
// DMA scope covers the two 16-bit sound register writes of the actual DMA word.
// CPU writes, unrelated DMA, and FIFO reset padding are never tagged.
struct DmaTag {U32 source=0,dest=0;};
inline DmaTag& dma(){static thread_local DmaTag d;return d;}
struct DmaWord {
    DmaTag old;
    DmaWord(U32 s,U32 d):old(dma()){
        dma()={};
        if(active()&&(d==0x040000a0u||d==0x040000a4u))dma()={s,d};
    }
    ~DmaWord(){dma()=old;}
};
inline U32 source(unsigned reg){const auto d=dma();return d.source&&reg>= (d.dest&0xffu)&&reg< (d.dest&0xffu)+4 ? d.source+reg-(d.dest&0xffu):0;}

struct Captured {Block fixed{};std::int64_t id=0;unsigned slot=0,segment=0;bool ready=false;
    // Exact converter output, copied after the previous mixer call has finished.
    std::array<std::array<unsigned char,slot_bytes>,2> converted{};
    bool snapshot=false;
};
struct Event {
    double time=0, period=0, gain=0; U32 addr=0; int dac=0,route=0,shift=0;
    bool mapped=false; unsigned lane=0,segment=0,mult=1,phase=0;
    std::int64_t id=-1, capture_limit=std::numeric_limits<std::int64_t>::max(); double coord=0,anchor_t=0,anchor_x=0;
};
struct Model {std::int64_t id=-1;unsigned lane=0,mult=1,phase=0;};
struct Channel {
    std::deque<Event> events;
    std::size_t pending=0;
    unsigned run=0;
};
using Packet=std::array<std::uint16_t,packet*2>;
struct Native {Packet mix{},pcm[2]{};std::int64_t start=0;};
struct Candidate {bool valid=false;Frame value{};};

struct Engine {
    std::deque<Captured> blocks;
    std::int64_t next_id=0,cursor=0;
    unsigned segment=0,epoch=1;
    Channel ch[2];
    std::deque<Native> native;
    Packet out{};
    void reset(bool clock=false){blocks.clear();native.clear();for(auto& c:ch)c=Channel{};++epoch;++segment;if(clock)cursor=0;}
    void push(Block b,int dst,const unsigned char* ew=nullptr){
        if(dst<0)return;
        Captured next;next.fixed=b;next.id=next_id++;next.slot=unsigned(dst);next.segment=segment;
        if(!blocks.empty()){
            auto& prev=blocks.back();
            if(unsigned(dst)==(prev.slot+1)%3){
                // At the next converter entry the prior slot has been fully
                // written, and the three-slot rotation has not overwritten it.
                if(ew){for(unsigned k=0;k<2;++k)std::memcpy(prev.converted[k].data(),ew+(base_addr-0x02000000u)+k*bank_bytes+prev.slot*slot_bytes,slot_bytes);prev.snapshot=true;}
                correct(prev.fixed,next.fixed);prev.ready=true;
            }
            else {next.segment=++segment;}
        }
        blocks.push_back(std::move(next));
        while(blocks.size()>48)blocks.pop_front();
    }
    const Captured* get(std::int64_t id)const{
        if(blocks.empty()||id<blocks.front().id||id>blocks.back().id)return nullptr;
        return &blocks[std::size_t(id-blocks.front().id)];
    }
    static double lane(const Frame& f,unsigned l){return l?f.r:f.l;}
    static bool same_region(U32 a,U32 b){return mixer_address(a)&&mixer_address(b)&&bank(a)==bank(b)&&slot(a)==slot(b);}
    static double coordinate(const Event& e,const Model& m){const int o=int(offset(e.addr));return double(m.id)*N+(m.mult==1?double(o%int(N)):double(o-int(m.phase))/2.0);}
    // V6: exact converted DMA bytes, not guessed q8/interpolation rules.
    // The real V5 diagnostic identifies bank 0 as decoded lane 1 and bank 1
    // as lane 0, each consuming 1056 bytes per 528-frame mixer block.
    bool verify_converted(const Channel& c,std::size_t a,std::size_t b,const Captured& p)const{
        if(!p.snapshot||!p.ready||a>=b)return false;
        const auto& first=c.events[a];
        if(!mixer_address(first.addr)||p.slot!=slot(first.addr))return false;
        const auto k=bank(first.addr);
        for(std::size_t i=a;i<b;++i){const auto& e=c.events[i];
            if(!same_region(first.addr,e.addr)||p.id>e.capture_limit||
               byte_signed(p.converted[k][offset(e.addr)])!=e.dac)return false;
        }
        return true;
    }
    Model find_converted(const Channel& c,std::size_t a,std::size_t b)const{
        if(a>=b||!mixer_address(c.events[a].addr))return {};
        const auto& f=c.events[a];const unsigned l=1-bank(f.addr);
        // A continuous sequence is the strongest generation identifier. Never
        // reselect the half-sample phase based on the current music waveform.
        if(a&&c.events[a-1].mapped){const auto& prev=c.events[a-1];
            for(auto id:{prev.id,prev.id+1}){const auto* p=get(id);if(!p||p->segment!=prev.segment)continue;
                Model m{id,l,2,0};if(prev.lane==l&&std::abs(coordinate(f,m)-prev.coord-.5)<1e-7&&verify_converted(c,a,b,*p))return m;
            }
        }
        // The newest completed, exact byte-matching slot that existed when
        // DMA fetched the data is the producer. Older slots may still be in
        // the FIFO during conversion; the exact byte check protects that case.
        for(auto it=blocks.rbegin();it!=blocks.rend();++it){
            if(verify_converted(c,a,b,*it))return Model{it->id,l,2,0};
        }
        return {};
    }
    void map_pending(unsigned k,double until){
        auto& c=ch[k];
        while(c.pending<c.events.size()&&c.events[c.pending].time<=until){
            const auto a=c.pending;std::size_t b=a+1;
            // Keep a complete contiguous DMA slot together, including both
            // byte phases. Do not split on 128-byte boundaries or the midpoint.
            while(b<c.events.size()&&b-a<slot_bytes){const auto& p=c.events[b-1];const auto& q=c.events[b];
                if(!p.addr||!q.addr||!same_region(p.addr,q.addr)||q.addr!=p.addr+1||std::abs(q.time-p.time-p.period*.5)>1.0)break;
                ++b;
            }
            // Four-packet lookahead normally means the complete slot is here.
            // An incomplete last slot may be handled once more events arrive.
            if(b==c.events.size()&&b-a<slot_bytes&&c.events[b-1].addr&&offset(c.events[b-1].addr)!=slot_bytes-1)break;
            finish(k,b);
        }
    }
    void finish(unsigned k,std::size_t b){auto& c=ch[k];const std::size_t a=c.pending;if(b<=a)return;
        const Model m=find_converted(c,a,b);const auto* p=get(m.id);
        for(std::size_t i=a;i<b;++i){auto& e=c.events[i];
            if(!p)continue;
            e.mapped=true;e.id=m.id;e.segment=p->segment;e.lane=m.lane;e.mult=m.mult;e.phase=m.phase;e.coord=coordinate(e,m);
            // Anchor the sinc reconstruction to actual FIFO playback time;
            // use one continuous source clock across matched chunks/blocks.
            e.anchor_t=e.time;e.anchor_x=e.coord;
            if(i){const auto& q=c.events[i-1];if(q.mapped&&q.segment==e.segment&&q.lane==e.lane&&q.mult==e.mult&&q.phase==e.phase&&std::abs(e.coord-q.coord-1.0/e.mult)<1e-7&&std::abs(e.period-q.period)<1e-7&&std::abs(e.time-(q.anchor_t+(e.coord-q.anchor_x)*e.period))<1.0){e.anchor_t=q.anchor_t;e.anchor_x=q.anchor_x;}}
        }
        c.pending=b;
    }
    void event(unsigned k,double t,double period,U32 addr,int dac,int route,int shift,double gain,std::int64_t capture_limit=std::numeric_limits<std::int64_t>::max()){
        auto& c=ch[k];
        if(!mixer_address(addr))addr=0;
        // Native events can be simultaneous (DMA/control timing). Never let
        // nonmonotonic events poison time lookup.
        if(!c.events.empty()&&t<=c.events.back().time)return;
        Event e;e.time=t;e.period=period;e.addr=addr;e.dac=byte_signed(unsigned(dac)&255);e.route=route;e.shift=shift;e.gain=gain;e.capture_limit=capture_limit;c.events.push_back(e);
        // Bound memory even if a frontend stops draining sound.
        while(c.events.size()>16384&&c.pending>1){c.events.pop_front();--c.pending;}
        if(c.events.size()>16384){c.events.pop_front();if(c.pending)--c.pending;c.run=0;}
    }
    bool sample(std::int64_t i,unsigned seg,unsigned l,double& v)const{
        if(i<0)return false;
        const auto* b=get(i/N);if(!b||!b->ready||b->segment!=seg)return false;
        v=lane(b->fixed[unsigned(i%N)],l);return true;
    }
    Candidate candidate(unsigned k,double t)const{
        Candidate z;const auto& c=ch[k];
        auto it=std::upper_bound(c.events.begin(),c.events.end(),t,[](double x,const Event& e){return x<e.time;});
        if(it==c.events.begin()||it==c.events.end())return z;
        const auto& e=*(it-1);const auto& n=*it;
        if(!e.mapped||!n.mapped||!e.route||e.route!=n.route||e.shift!=n.shift||e.gain!=n.gain||e.gain<=0||e.gain>4||e.segment!=n.segment||e.lane!=n.lane||e.mult!=n.mult||e.phase!=n.phase||std::abs(n.coord-e.coord-1.0/e.mult)>1e-7)return z;
        if(std::abs(n.time-e.time-e.period/e.mult)>1.0||e.period<=0||n.anchor_t!=e.anchor_t||n.anchor_x!=e.anchor_x)return z;
        double x=e.anchor_x+(t-e.anchor_t)/e.period;
        if(std::abs(x-e.coord)>2.0)return z;
        auto p=std::int64_t(std::floor(x));unsigned ph=std::min(999u,unsigned((x-p)*1000));double v=0;
        for(int j=-10;j<=10;++j){double s;if(!sample(p+j,e.segment,e.lane,s))return z;v+=s*sinc_coeff[ph][j+10];}
        // Native Direct Sound synth: 0.66/256 * volume, signed DAC byte
        // represents 128 pre-DAC units, output is signed PCM16 (32768 scale).
        v*=.66*e.gain/double(1u<<unsigned(e.shift));
        z.valid=true;z.value={e.route&2?v:0.0,e.route&1?v:0.0};return z;
    }
    const Packet& process(Native p){
        native.push_back(std::move(p));
        if(native.size()<=delay_packets){out.fill(0);return out;}
        const Native q=std::move(native.front());native.pop_front();out=q.mix;
        for(unsigned k=0;k<2;++k)map_pending(k,double(q.start+packet+ramp+2));
        std::array<std::array<Candidate,packet+ramp>,2> c{};
        std::array<std::array<double,packet>,2> weights{};
        for(unsigned k=0;k<2;++k){
            for(unsigned i=0;i<packet+ramp;++i)c[k][i]=candidate(k,double(q.start+i));
            unsigned future=0;std::array<unsigned,packet> back{};
            for(int i=int(packet+ramp)-1;i>=0;--i){future=c[k][unsigned(i)].valid?std::min(ramp,future+1):0;if(i<int(packet))back[unsigned(i)]=future;}
            for(unsigned i=0;i<packet;++i){auto& run=ch[k].run;run=c[k][i].valid?std::min(ramp,run+1):0;unsigned n=std::min(run,back[i]);weights[k][i]=.5-.5*std::cos(pi*n/ramp);}
        }
        for(unsigned i=0;i<packet;++i)for(unsigned l=0;l<2;++l){unsigned at=2*i+l;double orig=signed16(q.mix[at]),d=0;
            if(orig<=-32768||orig>=32767)continue; // never try to invert native clipping
            for(unsigned k=0;k<2;++k)if(weights[k][i]>0){double pcm=signed16(q.pcm[k][at]);if(pcm<=-32768||pcm>=32767)continue;d+=weights[k][i]*(lane(c[k][i].value,l)-pcm);}
            double lim=std::max(-32768.0-orig,std::min(32767.0-orig,d));
            out[at]=std::uint16_t(quantize(orig+lim));
        }
        for(auto& v:ch){while(v.events.size()>2&&v.pending>1&&v.events[1].time<double(q.start+packet-2)){v.events.pop_front();--v.pending;}}
        return out;
    }
};
inline Engine& engine(){static Engine e;return e;}
inline void reset(){if(active())engine().reset();}
inline void set_active(bool b){if(active()&&!b)engine().reset(true);active_flag()=b;}
inline void clock_reset(){if(active())engine().reset(true);}
inline unsigned epoch(){return active()?engine().epoch:0;}
inline void capture(Block b,int dst,const unsigned char* ew=nullptr){if(active())engine().push(std::move(b),dst,ew);}
} // namespace gs_boundary_pcm
