"""Decode captured game-generated pre-quantization stereo into a native-rate or sinc-resampled WAV."""
import argparse, array, collections, math, pathlib, struct, sys, wave
RATE=31536

def signed(v):
    return (v & 0xffff)-65536 if v&0x8000 else v&0xffff

def parse(path, swap=False):
    raw=path.read_bytes()
    record=4+528*4
    if not raw.startswith(b'GSPRE002') or (len(raw)-8)%record:
        raise ValueError('Expected complete GSPRE002 mixer blocks; old V1 captures cannot be decoded by this version.')
    l=array.array('h'); r=array.array('h'); dest=collections.Counter()
    n=(len(raw)-8)//record
    if not n: raise ValueError('No complete mixer blocks captured.')
    last=None; jumps=0; over=0; peak=0; converter_flags=0
    order=(0x02003a90,0x02003eb0,0x020042d0)
    for offset in range(8,len(raw),record):
        dst=struct.unpack_from('<I',raw,offset)[0]
        if dst not in order: raise ValueError('Unexpected DMA buffer destination.')
        if last is not None and dst!=order[(order.index(last)+1)%3]: jumps+=1
        last=dst; dest[dst]+=1
        for (v,) in struct.iter_unpack('<I',raw[offset+4:offset+record]):
            a=signed(v); b=signed(v>>16)
            peak=max(peak,abs(a),abs(b)); over+=(abs(a)>16383)+(abs(b)>16383)
            rounded=(v+0x00400040)&0xffffffff
            converter_flags+=bool((rounded^(rounded<<1))&0x80008000)
            # Retain signed 16-bit values directly; 6 dB lower than V1 gain.
            # Additional 2 dB headroom protects against interpolation overshoot.
            a=round(a*0.7943282347); b=round(b*0.7943282347)
            if swap: a,b=b,a
            l.append(a);r.append(b)
    print(f'Complete blocks: {n}; stereo frames: {len(l)}; nominal duration: {len(l)/RATE:.3f}s')
    print('DMA buffers:',{hex(k):v for k,v in dest.items()},'sequence jumps:',jumps)
    print('Raw peak:',peak,'lanes outside nominal range:',over,'converter sign/overflow flags:',converter_flags)
    if jumps: print('WARNING: DMA sequence has discontinuities (e.g. resets, save-state loads or missing blocks).')
    return l,r

def sinc_resample(l,r,rate):
    if rate==RATE:
        for a,b in zip(l,r): yield a,b
        return
    half=24; phases=512
    # Polyphase fractional-delay reconstruction with Blackman-windowed sinc.
    # The native Nyquist limit remains; no extra 7/10/13 kHz filter is applied.
    coeff=[]; fc=min(1.0,rate/RATE)*0.97
    for phase in range(phases):
        f=phase/phases; w=[]
        for k in range(-half+1,half+1):
            d=k-f; x=math.pi*fc*d
            w.append(fc*(math.sin(x)/x if x else 1.0)*(.42+.5*math.cos(math.pi*d/half)+.08*math.cos(2*math.pi*d/half)))
        total=sum(w); coeff.append([v/total for v in w])
    lp=array.array('h',[0])*half+l+array.array('h',[0])*half
    rp=array.array('h',[0])*half+r+array.array('h',[0])*half
    for i in range(round(len(l)*rate/RATE)):
        q,rem=divmod(i*RATE,rate); phase=(rem*phases)//rate; w=coeff[phase]; start=q+1
        a=sum(x*y for x,y in zip(lp[start:start+2*half],w)); b=sum(x*y for x,y in zip(rp[start:start+2*half],w))
        yield max(-32768,min(32767,round(a))),max(-32768,min(32767,round(b)))

def main():
    ap=argparse.ArgumentParser();ap.add_argument('capture',type=pathlib.Path);ap.add_argument('wav',type=pathlib.Path);ap.add_argument('--native',action='store_true');ap.add_argument('--swap',action='store_true');a=ap.parse_args()
    if a.wav.resolve()==a.capture.resolve() or a.wav.exists(): raise ValueError('Choose a new WAV filename.')
    l,r=parse(a.capture,a.swap); rate=RATE if a.native else 48000
    with wave.open(str(a.wav),'wb') as w:
        w.setnchannels(2);w.setsampwidth(2);w.setframerate(rate)
        buf=bytearray()
        for x,y in sinc_resample(l,r,rate):
            buf+=struct.pack('<hh',x,y)
            if len(buf)>=65536: w.writeframesraw(buf);buf.clear()
        if buf: w.writeframesraw(buf)
    print('WAV:',a.wav,rate,'Hz')
if __name__=='__main__':
    try: main()
    except Exception as e: print('ERROR:',e,file=sys.stderr);sys.exit(1)
