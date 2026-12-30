#pragma once
#include <stdint.h>
#include <math.h>

// 32 MHz / 12 / 64. Use FFT bins 0..1572 plus a direct DFT at the exact 16 kHz edge.
namespace AudioFFT {
constexpr int N=4096, bins=1574;
constexpr float tau=6.28318530718f;
static float re[N], im[N];

// Periodic Hann, coherent gain 0.5. Output is attenuation in 0.5 dB
// increments (0 = full scale, 240 = -120 dBFS). DC has no mirror bin.
inline void transform(const int16_t *samples, uint8_t *out) {
  // 16000 / (32000000 / 768) = 48/125 cycles per sample.
  // A periodic phasor keeps the last point exactly at the requested boundary.
  static float edgeR[125], edgeI[125];
  static bool initialized=false;
  if (!initialized) {
    for (int k=0;k<125;++k) {
      float angle=tau*((48*k)%125)/125;
      edgeR[k]=cosf(angle); edgeI[k]=-sinf(angle);
    }
    initialized=true;
  }
  float lastR=0,lastI=0;
  for (int i=0;i<N;++i) {
    re[i]=samples[i]*(0.5f-0.5f*cosf(tau*i/N));
    im[i]=0;
    lastR+=re[i]*edgeR[i%125]; lastI+=re[i]*edgeI[i%125];
  }
  for (int i=1,j=0;i<N;++i) {
    int bit=N/2;
    while (j&bit) { j^=bit; bit>>=1; }
    j^=bit;
    if (i<j) { float tmp=re[i]; re[i]=re[j]; re[j]=tmp; }
  }
  for (int len=2;len<=N;len*=2) {
    const float stepR=cosf(tau/len),stepI=-sinf(tau/len);
    float wr=1,wi=0;
    for (int k=0;k<len/2;++k) {
      for (int a=k;a<N;a+=len) {
        const int b=a+len/2;
        float r=wr*re[b]-wi*im[b], v=wr*im[b]+wi*re[b];
        re[b]=re[a]-r; im[b]=im[a]-v;
        re[a]+=r; im[a]+=v;
      }
      float next=wr*stepR-wi*stepI;
      wi=wi*stepR+wr*stepI; wr=next;
    }
  }
  re[bins-1]=lastR; im[bins-1]=lastI;
  for (int i=0;i<bins;++i) {
    const float scale=(i?4.0f:2.0f)/(N*32768.0f);
    float power=(re[i]*re[i]+im[i]*im[i])*scale*scale;
    float attenuation=-20.0f*log10f(fmaxf(power,1e-12f));
    out[i]=uint8_t(fmaxf(0.0f,fminf(240.0f,attenuation))+0.5f);
  }
}
}
