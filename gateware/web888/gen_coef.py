# Half-band low-pass, 303 taps: 152 non-zero besides the centre, symmetric, so 76 values, 18 bit, scale 2^18.
# Pass to 29.70 MHz, stop from 31.74 MHz at 122.88 MS/s: 31.32 and 33.48 MHz at the 129.6 MS/s it runs at. Writes hb_coef.vh (a function k -> value).
import numpy as np, sys
N=303; c=N//2; n=np.arange(N)-c
h=0.5*np.sinc(n/2)*np.kaiser(N,0.1102*(80-8.7)); h[c]=0
q=np.round(h/h.sum()*0.5*2**18).astype(int)
k=q[0::2][:76]; d=(2**17-2*k.sum()); assert d%2==0; k[75]+=d//2          # DC gain exactly 1
if __name__=='__main__':
    with open(sys.argv[1],'w') as f:
        f.write('// made by gen_coef.py\nfunction signed [17:0] hb_coef(input integer k);\n  case (k)\n')
        for i,v in enumerate(k): f.write('    %d: hb_coef = %s18\'sd%d;\n'%(i,'-' if v<0 else '',abs(v)))
        f.write("    default: hb_coef = 18'sd0;\n  endcase\nendfunction\n")
    full=np.zeros(N); full[0::2]=np.r_[k,k[::-1]]; full[c]=2**17; H=abs(np.fft.rfft(full/2**18,1<<17)); fr=np.arange(len(H))*122.88/(1<<17)
    db=20*np.log10(H+1e-12); print('ripple to 29.70 MHz %.4f dB; stop from 31.74 MHz %.1f dB; at 30.72 %.2f dB'%(np.ptp(db[fr<=29.7]),db[fr>=31.74].max(),db[np.argmin(abs(fr-30.72))]))
