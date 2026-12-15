"""Decode captured game-generated pre-quantization stereo into a native-rate or sinc-resampled WAV."""
import argparse, array, collections, math, pathlib, struct, sys, wave
RATE=31536

def signed(v):
    return (v & 0xffff)-65536 if v&0x8000 else v&0xffff

def parse(path, swap=False):
    raw=path.read_bytes()
    if not raw.startswith(b'GSPRE001') or (len(raw)-8)%20: raise ValueError('Missing or truncated GSPRE001 capture.')
    l=array.array('h'); r=array.array('h'); runs=collections.Counter(); dest=collections.Counter(); resets=0; gaps=0; last=None; clipped=0; maxabs=0
    for addr,dst,rem,a,b in struct.iter_unpack('<5I',raw[8:]):
        runs[rem]+=1; dest[dst>>16]+=1
        if last is not None:
            prev_addr,prev_dst,prev_rem=last
            if addr==0x03006fc0: resets+=1
            elif addr!=prev_addr+8: gaps+=1
        last=(addr,dst,rem)
        for v in (a,b):
            # Lower lane is routed to second DMA buffer by the inspected converter;
            # provisional stereo assignment, --swap available for A/B validation.
            x=signed(v); y=signed(v>>16)
            if swap: x,y=y,x
            maxabs=max(maxabs,abs(x),abs(y)); clipped+=(abs(x)>16383)+(abs(y)>16383)
            l.append(max(-32768,min(32767,x*2))); r.append(max(-32768,min(32767,y*2)))
    if not l: raise ValueError('No matching mixer instructions recorded.')
    print(f'Frames: {len(l)}; approximate duration: {len(l)/RATE:.3f}s; buffer resets: {resets}; nonsequential non-reset addresses: {gaps}')
    print('DMA destination high words:', {hex(k):v for k,v in dest.items()})
    print(f'Peak raw lane magnitude: {maxabs}; samples outside nominal signed 15-bit range: {clipped}')
    print('Converter countdown range:',min(runs),max(runs))
    if gaps: print('WARNING: capture has unexpected address jumps; output is experimental.')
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
