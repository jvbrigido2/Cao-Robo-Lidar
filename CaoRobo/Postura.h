#pragma once
#include "Geometria.h"

namespace cao {
// X para frente, Y para a esquerda. Uma pata do lado alto deve encurtar.
inline float ajustePostura(int perna, Ponto alvo, float rolagem, float arfagem) {
  Ponto quadril=origem(perna);
  float dz=0.45f*((quadril.y+alvo.y)*sinf(rolagem)
                 -(quadril.x+alvo.x)*sinf(arfagem));
  return fmaxf(-10.f,fminf(10.f,dz)); // mm
}
}
