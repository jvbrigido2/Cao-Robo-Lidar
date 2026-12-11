#include <Arduino.h>
#include <initializer_list>
#include "Geometria.h"
#include "LidarA1.h"
#include "Imu6050.h"
#include "Postura.h"

// Simulação serial por padrão. Altere para true para exigir o scanner na bancada.
constexpr bool USAR_IMU = true; // false para ensaio sem o módulo.
constexpr int SDA_IMU=8, SCL_IMU=9;
Imu6050 imu;
bool imuPronta=false;
float correcaoZ[4]={};
constexpr bool USAR_LIDAR = false;
constexpr int RX_LIDAR=16, TX_LIDAR=17;
HardwareSerial uartLidar(1);
LidarA1 lidar(uartLidar);
float fase=0;
bool andando=false;
uint32_t ultimoTick=0;
float filtro1=0, filtro2=0, velocidade=0;

void congelar() {
  andando=false;
  filtro1=filtro2=velocidade=0;
}

void setup() {
  Serial.begin(115200);
  if (USAR_IMU && !imu.iniciar(SDA_IMU,SCL_IMU))
    Serial.println("Falha MPU-6050. Confira a montagem, nivele o chassi e reinicie.");
  if (USAR_LIDAR) lidar.iniciar(RX_LIDAR,TX_LIDAR);
  Serial.println("Telemetria em graus. g = iniciar, p = pausar. Ordem DE DD TE TD.");
  ultimoTick=millis();
}

void loop() {
  if (USAR_LIDAR) lidar.atualizar();
  bool livre=!USAR_LIDAR || lidar.livre();
  while (Serial.available()) {
    char comando=Serial.read();
    if (comando=='g' && livre && (!USAR_IMU || imuPronta)) andando=true;
    if (comando=='p') andando=false;
  }
  if (!livre && (andando || velocidade>0)) {
    congelar();
    Serial.println("Pausa do LiDAR. Quando o campo estiver livre, envie g.");
  }
  uint32_t agora=millis(), dt=agora-ultimoTick;
  if (dt<20) return;
  ultimoTick=agora;
  if (dt>100) congelar();
  bool leituraValida=!USAR_IMU || imu.atualizar(dt*0.001f);
  if (!leituraValida) {
    if (imuPronta) Serial.println("Pausa da IMU. Recupere a leitura e envie g.");
    congelar();
  }
  imuPronta=leituraValida;
  // Três filtros em cascata suavizam a velocidade da fase em partidas e pausas.
  float ganho=-expm1f(-float(dt)/180.0f);
  float vAnterior=velocidade;
  filtro1+=ganho*((andando ? 1.f : 0.f)-filtro1);
  filtro2+=ganho*(filtro1-filtro2);
  velocidade+=ganho*(filtro2-velocidade);
  if (!andando && velocidade<0.00001f && filtro1<0.00001f) velocidade=0;
  fase=cao::fracao(fase+0.5f*(vAnterior+velocidade)*dt/(1000*cao::CICLO));

  cao::Angulos juntas[4];
  for (int i=0;i<4;++i) {
    bool emVoo;
    cao::Ponto pe=cao::alvo(i,fase,emVoo);
    if (USAR_IMU && imuPronta && dt<=100 && livre) {
      float desejado=cao::ajustePostura(i,pe,imu.rolagem(),imu.arfagem());
      float limite=25.f*dt*0.001f; // velocidade da correção, em mm por atualização
      correcaoZ[i]+=fmaxf(-limite,fminf(limite,desejado-correcaoZ[i]));
    }
    pe.z+=correcaoZ[i];
    if (!cao::inversa(i,pe,juntas[i])) {
      congelar();
      Serial.println("Alvo fora do alcance.");
      return;
    }
  }
  // Referências de posição das 12 juntas na saída dos redutores.
  // O adaptador do controlador físico deve ser implementado aqui após calibração.
  Serial.print(agora); Serial.print(','); Serial.print(fase,4);
  Serial.print(','); Serial.print(andando);
  Serial.print(','); Serial.print(USAR_LIDAR ? (livre ? "livre" : "bloqueado") : "simulado");
  for (const auto &a : juntas) {
    for (float rad : {a.lateral,a.quadril,a.joelho}) {
      Serial.print(','); Serial.print(rad*180/cao::PI_F,2);
    }
  }
  Serial.print(','); Serial.print(!USAR_IMU ? "sem_imu" : (imuPronta ? "imu_ok" : "imu_bloqueada"));
  Serial.print(','); Serial.print(imu.rolagem()*180/cao::PI_F,2);
  Serial.print(','); Serial.print(imu.arfagem()*180/cao::PI_F,2);
  Serial.println();
}
