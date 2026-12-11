#pragma once
#include <Arduino.h>
#include <math.h>

// RPLIDAR A1, UART 115200, protocolo SCAN padrão de 5 bytes por amostra.
// Requer rotação do motor do scanner pelo circuito do fabricante.
class LidarA1 {
  HardwareSerial &porta;
  uint8_t descritor=0, n=0, bytes[5]={};
  bool pronto=false, temInicio=false, liberado=false, bloqueio=false;
  uint8_t setores=0;
  uint32_t ultimaVolta=0, ultimoPedido=0;
  enum { LIMIAR_MM=350, ALCANCE_MM=8000 };
  void iniciarVarredura() {
    porta.write(0xA5); porta.write(0x20);
    ultimoPedido=millis(); descritor=0; pronto=false; n=0;
    temInicio=false; liberado=false; bloqueio=false; setores=0;
  }
  void amostra() {
    float grau=((bytes[1]>>1) | (uint16_t(bytes[2])<<7))/64.0f;
    float mm=(bytes[3] | (uint16_t(bytes[4])<<8))/4.0f;
    if (bytes[0]&1) {
      liberado=temInicio && setores==7 && !bloqueio;
      ultimaVolta=millis(); temInicio=true; setores=0; bloqueio=false;
    }
    if (grau>180) grau-=360;
    if (!temInicio || fabsf(grau)>25 || !(bytes[0]>>2) || mm<=0 || mm>ALCANCE_MM) return;
    setores |= 1u << (grau < -8 ? 0 : (grau > 8 ? 2 : 1));
    if (mm<LIMIAR_MM) { bloqueio=true; liberado=false; }
  }
public:
  explicit LidarA1(HardwareSerial &s):porta(s) {}
  void iniciar(int rx, int tx) {
    porta.begin(115200,SERIAL_8N1,rx,tx);
    porta.write(0xA5); porta.write(0x25); // STOP antes de reiniciar o fluxo
    porta.flush(); delay(10);
    while (porta.available()) porta.read();
    iniciarVarredura();
  }
  void atualizar() {
    static const uint8_t cab[]={0xA5,0x5A,0x05,0x00,0x00,0x40,0x81};
    for (int limite=0; limite<600 && porta.available(); ++limite) {
      uint8_t b=porta.read();
      if (!pronto) {
        descritor=(b==cab[descritor]) ? descritor+1 : (b==cab[0]);
        if (descritor==sizeof(cab)) pronto=true;
        continue;
      }
      if (n==0 && ((b^(b>>1))&1)==0) continue;
      if (n==1 && !(b&1)) { n=0; continue; }
      bytes[n++]=b;
      if (n==5) { n=0; amostra(); }
    }
    if (!pronto && millis()-ultimoPedido>1500) iniciarVarredura();
  }
  bool livre() const { return pronto && liberado && millis()-ultimaVolta<450; }
};
