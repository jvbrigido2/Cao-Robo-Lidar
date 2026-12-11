#pragma once
#include <math.h>

namespace cao {
// Milímetros, segundos e radianos. X para frente, Y para esquerda e Z para cima.
constexpr float PI_F = 3.14159265358979f;
constexpr float CORPO_X = 340, CORPO_Y = 160, ALTURA = 236;
constexpr float COXA = 150, CANELA = 150, ABERTURA = 28;
constexpr float CICLO = 2.4f, AVANCO = 88, ELEVACAO = 30, BALANCO = 0.45f;
constexpr float inicio[4] = {0.0f, 0.5f, 0.5f, 0.0f}; // DE, DD, TE, TD
struct Ponto { float x,y,z; };
struct Angulos { float lateral, quadril, joelho; };
inline float fracao(float x) { return x-floorf(x); }
inline Ponto origem(int i) {
  return {(i<2 ? 1 : -1)*CORPO_X/2, (i%2==0 ? 1 : -1)*CORPO_Y/2, 0};
}
inline Ponto alvo(int i, float fase, bool &voo) {
  float u=fracao(fase-inicio[i]);
  voo=u<BALANCO;
  float s=voo ? u/BALANCO : 1;
  // A pata acelera e desacelera em relação ao solo durante o balanço.
  float suavizado=s*s*s*(10+s*(-15+6*s));
  float x=AVANCO*(suavizado-u-(1-BALANCO)/2);
  float z=64*ELEVACAO*s*s*s*(1-s)*(1-s)*(1-s);
  return {x,(i%2==0 ? ABERTURA : -ABERTURA),z-ALTURA};
}
inline bool inversa(int /*perna*/, Ponto p, Angulos &a) {
  float r=hypotf(p.y,p.z);
  float c=(p.x*p.x+r*r-COXA*COXA-CANELA*CANELA)/(2*COXA*CANELA);
  if (!isfinite(c) || c < -1 || c > 1 || p.z>=0) return false;
  float j=-acosf(c); // Flexão para trás nas quatro pernas.
  a={atan2f(p.y,-p.z),
     atan2f(p.x,r)+atan2f(CANELA*sinf(j),COXA+CANELA*cosf(j)),j};
  return true;
}
inline void direta(Angulos a, Ponto &k, Ponto &pe) {
  float r=COXA*cosf(a.quadril);
  k={COXA*sinf(a.quadril),r*sinf(a.lateral),-r*cosf(a.lateral)};
  float distal=a.quadril-a.joelho;
  r+=CANELA*cosf(distal);
  pe={k.x+CANELA*sinf(distal),r*sinf(a.lateral),-r*cosf(a.lateral)};
}
}
