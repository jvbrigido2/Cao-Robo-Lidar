#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <math.h>

class Imu6050 {
  static constexpr uint8_t endereco=0x68; // AD0 ligado ao GND
  static constexpr float grau=0.01745329252f;
  float zeroX=0, zeroY=0;
  float roll=0, pitch=0;
  bool configurada=false, referencia=false;

  bool escrever(uint8_t reg, uint8_t valor) {
    Wire.beginTransmission(endereco); Wire.write(reg); Wire.write(valor);
    return Wire.endTransmission()==0;
  }
  bool ler(uint8_t reg, uint8_t *dados, uint8_t n) {
    Wire.beginTransmission(endereco); Wire.write(reg);
    if (Wire.endTransmission(false)!=0) return false;
    if (Wire.requestFrom(endereco,n)!=n) return false;
    for (uint8_t i=0;i<n;++i) dados[i]=Wire.read();
    return true;
  }
  static int16_t palavra(const uint8_t *p) {
    return int16_t((uint16_t(p[0])<<8)|p[1]);
  }
  struct Amostra { float ax,ay,az,gx,gy,gz; };
  bool amostrar(Amostra &v) {
    uint8_t b[14];
    if (!ler(0x3B,b,sizeof(b))) return false;
    v={palavra(b)/16384.f,palavra(b+2)/16384.f,palavra(b+4)/16384.f,
       palavra(b+8)/131.f, palavra(b+10)/131.f, palavra(b+12)/131.f};
    return true;
  }
public:
  float rolagem() const {return roll;}
  float arfagem() const {return pitch;}
  bool iniciar(int sda,int scl) {
    if (!Wire.begin(sda,scl,400000)) return false;
    Wire.setTimeOut(15);
    uint8_t id;
    if (!ler(0x75,&id,1) || id!=0x68 || !escrever(0x6B,1)) return false;
    delay(100);
    if (!escrever(0x1A,4) || !escrever(0x1B,0) || !escrever(0x1C,0)) return false;
    delay(100);
    // Dois segundos de amostras com o chassi parado e nivelado.
    float somaX=0,somaY=0;
    for (int i=0;i<200;++i) {
      Amostra v;
      if (!amostrar(v) || fabsf(v.ax)>.1f || fabsf(v.ay)>.1f ||
          fabsf(v.az-1.f)>.1f || fabsf(v.gx)>5 || fabsf(v.gy)>5 ||
          fabsf(v.gz)>5) return false;
      somaX+=v.gx; somaY+=v.gy; delay(10);
    }
    zeroX=somaX/200; zeroY=somaY/200;
    configurada=true;
    return true;
  }
  bool atualizar(float dt) {
    Amostra v;
    if (!configurada || !amostrar(v)) { referencia=false; return false; }
    const float norma=hypotf(hypotf(v.ax,v.ay),v.az);
    const bool gravidadeValida=fabsf(norma-1.f)<0.12f;
    float ra=atan2f(v.ay,v.az), pa=atan2f(-v.ax,hypotf(v.ay,v.az));
    if (!referencia || dt>0.1f) {
      if (!gravidadeValida) { referencia=false; return false; }
      roll=ra; pitch=pa; referencia=true;
    } else {
      // Aproximação de pequenos ângulos para o trote reto.
      roll+=(v.gx-zeroX)*grau*dt; pitch+=(v.gy-zeroY)*grau*dt;
      if (gravidadeValida) {
        float ganho=1.f-expf(-dt/0.4f);
        roll+=ganho*(ra-roll); pitch+=ganho*(pa-pitch);
      }
    }
    return fabsf(roll)<25*grau && fabsf(pitch)<25*grau;
  }
};
