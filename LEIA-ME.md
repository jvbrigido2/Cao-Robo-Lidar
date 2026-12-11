# Cão robô com ESP32-S2-WROOM

## Ver a caminhada

Abra simulacao.html em um navegador. A animação usa 240 poses por ciclo, calculadas pelo mesmo arquivo Geometria.h do firmware. O verde indica contato com o chão e o laranja identifica as duas patas em balanço. A reprodução começa em meia velocidade, com opções para pausar e percorrer o ciclo.

## Usar o firmware na bancada

1. Extraia a pasta CaoRobo inteira. Abra CaoRobo/CaoRobo.ino na Arduino IDE com o pacote de placas “esp32 by Espressif Systems”.
2. Selecione a placa de desenvolvimento que contém o ESP32-S2-WROOM. Para uma placa genérica, o perfil ESP32S2 Dev Module é um ponto de partida. Use as configurações de flash e USB da sua placa.
3. Mantenha o corpo imóvel e nivelado durante a partida para calibrar o MPU-6050. Para testar só a serial sem o módulo, use USAR_IMU=false. Grave o sketch e abra o monitor serial a 115200 baud. Envie a letra **g** para iniciar a marcha virtual e **p** para desacelerar até a pausa. A partida e a pausa filtram a velocidade da marcha. A pausa conserva a pose alcançada.
4. Leia os campos CSV na ordem tempo_ms, fase_do_ciclo, pedido_de_marcha, estado_do_lidar e 12 ângulos em graus. Cada perna gera três valores na ordem abertura lateral, quadril e joelho. A ordem das pernas é dianteira esquerda, dianteira direita, traseira esquerda e traseira direita. Após os 12 ângulos, a linha inclui estado da IMU, rolagem e arfagem em graus. O intervalo nominal entre referências é 20 ms.

## Geometria e interpolação

A coxa e a canela medem **150 mm cada**, de eixo a eixo, conforme informado. O modelo supõe eixos lateral e de flexão coincidentes no quadril. A distância longitudinal entre quadris é 340 mm, a largura entre quadris é 160 mm, a altura do quadril ao chão é 236 mm e o afastamento lateral nominal de cada pé é 28 mm. Essas quatro medidas são hipóteses ajustáveis em Geometria.h. Se o quadril real tiver um elo entre os seus dois eixos, inclua esse deslocamento na cinemática.

O eixo X aponta para frente, Y para a esquerda e Z para cima. A inversa resolve a abertura lateral pela direção no plano YZ e a flexão pela lei dos cossenos. As quatro articulações dobram para trás. Com o tronco nivelado, em cada par diagonal os ângulos de quadril e joelho coincidem durante todo o ciclo. Os ângulos são relativos aos eixos do modelo.

O ciclo avança 88 mm em 2,4 s, com elevação máxima de 30 mm. Cada pata permanece 55% do ciclo em apoio. A dianteira esquerda e a traseira direita avançam juntas. Meio ciclo depois, avançam a dianteira direita e a traseira esquerda. Cada par fica em balanço por 1,08 s, seguido de 0,12 s com quatro patas em apoio. O tronco avança em linha reta e os pés em apoio ficam fixos no referencial do chão.

Para o intervalo de balanço, s vai de 0 a 1. No referencial do chão, o avanço é dado por 88 × (10s³ − 15s⁴ + 6s⁵) em milímetros. A elevação é 30 × 64s³(1 − s)³ em milímetros. As duas curvas têm primeira e segunda derivadas nulas nas extremidades. Isso mantém posição, velocidade e aceleração contínuas na transição com o apoio. As juntas recebem a cinemática inversa dessa trajetória. Os filtros de partida e pausa atuam sobre a velocidade da fase e preservam o caminho do pé.

O simulador mostra a cinemática em terreno plano. A estabilidade real também depende de massa, centro de gravidade, torque, limites de junta, folgas e atrito. Esses dados ainda precisam ser medidos.

## LiDAR A1 de 8 metros

O leitor assume um SLAMTEC RPLIDAR A1 compatível com a varredura padrão SCAN e UART a 115200 baud. O alcance válido configurado é 8.000 mm. Para o ensaio com sensor, altere USAR_LIDAR para true. Na montagem assumida, zero grau olha para frente. Ajuste os GPIOs à placa. O TX do scanner vai ao GPIO 16 (RX) e o RX do scanner vai ao GPIO 17 (TX) através de uma interface UART com níveis compatíveis. Siga a alimentação e o acionamento do motor de rotação especificados para seu módulo. O cabo USB do adaptador do scanner requer outra interface.

O exemplo pausa a geração de movimento quando detecta um retorno válido abaixo de 350 mm no setor frontal de ±25°. Esse limite é um parâmetro de demonstração. O leitor exige uma volta recente com retornos nos três subsetores frontais e bloqueia também em caso de dados vencidos. Essa escolha pode manter a marcha pausada em espaços sem retornos. Após a liberação, envie g para retomar. A pausa por bloqueio congela a referência imediatamente. A frenagem do mecanismo e a parada de emergência dependem do acionamento real.

## Integração dos 12 eixos HA-800

O firmware entrega posições desejadas **na saída dos redutores**. A saída implementada é a porta serial de bancada. Para comandar o conjunto físico, identifique o código completo e a opção de comando dos drives HA-800, a interface elétrica, os modelos dos atuadores e a configuração de escala, zero, sentido e limites de cada eixo. Um adaptador específico deve converter juntas[4] no protocolo de posição aceito pelos drives e supervisionar habilitação, posição medida e falhas.

Se a escala configurada for por volta da junta, use diretamente a referência angular de saída. Se for por volta do motor, considere a redução e a engrenagem eletrônica configurada no drive para aplicar a redução uma única vez. O GPIO do ESP32 trabalha em 3,3 V. Dimensione a interface de sinais conforme o manual do sufixo encontrado. Faça o primeiro comissionamento eixo a eixo, com a estrutura apoiada.

## Estabilização de postura com o MPU-6050

O módulo fica rígido no tronco, preferencialmente perto do centro do corpo, com X para frente, Y para a esquerda e Z para cima. No ESP32-S2, o exemplo usa GPIO 8 para SDA e GPIO 9 para SCL. Ligue o terra comum, mantenha AD0 em GND (endereço 0x68) e use alimentação e resistores de pull-up I²C compatíveis com o módulo e com a lógica de 3,3 V do ESP32. Confira se esses GPIOs estão disponíveis na sua placa.

Ligue o robô apoiado, imóvel e nivelado durante cerca de dois segundos. A calibração estima o desvio do giroscópio. Com a IMU ligada, envie g após a indicação imu_ok. Se a calibração inicial falhar, confira as ligações, nivele o corpo e reinicie a placa. Com o robô apoiado e os motores desligados, levante o lado esquerdo e acompanhe a rolagem positiva. Ao levantar a frente, a arfagem fica negativa.

O filtro complementar usa acelerômetro e giroscópio para estimar rolagem e arfagem. A correção encurta as pernas do lado alto e alonga as do lado baixo. Atua antes da cinemática inversa, com limite de 10 mm por pé e variação máxima de 25 mm/s. As fases do trote continuam sincronizadas. Com a inclinação, as referências angulares dos dois membros de uma diagonal podem diferir para nivelar o tronco. A perda de leitura ou uma inclinação estimada de 25° pausa a fase da caminhada e conserva a última correção. Após a recuperação, envie g novamente.

A simulação incluída representa o trote com o tronco nivelado. O firmware calcula referências de bancada. A resposta física da estabilização depende da integração dos HA-800, da calibração de cada junta e de testes no robô.
