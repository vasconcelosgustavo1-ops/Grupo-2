/*
  PROJETO INTEGRADO ESP32 - FAM / SENAI
  Sprint 1: OLED I2C + bateria ADC (media movel sem bloqueio) + calibracao
  Sprint 2: ESP-NOW + Ping-Pong (RTT ms) + LED + icone RSSI (4 barras)
  Sprint 3: microfone I2S (driver novo i2s_std.h) + DMA + RMS + VU-meter
  Sprint 4: reproducao de audio MAX98357A (removida do escopo)
  Sprint 5: botao PTT (GPIO 25) com interrupcao, debounce e anticolisao

  Compatibilidade-alvo: Arduino-ESP32 Core 3.x
  Bibliotecas:
  - ThingPulse ESP8266 and ESP32 OLED driver (SSD1306Wire)
  - ESP32 Arduino Core (WiFi, ESP-NOW, driver/i2s_std.h)

  LIGACAO DO BOTAO PTT:
  - Um terminal no GPIO 25 e o outro no GND (usa INPUT_PULLUP interno).

  IMPORTANTE:
  1) Grave ESTE MESMO sketch nas duas placas.
  2) Na placa #1, mantenha DEVICE_ID = 1 (tem prioridade no PTT).
  3) Na placa #2, altere DEVICE_ID para 2 antes de gravar.
*/

#include <Arduino.h>
#include <Wire.h>
#include "SSD1306Wire.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "driver/i2s_std.h"
#include <math.h>
#include <string.h>

// =====================================================
// 1. IDENTIFICACAO DA PLACA
// =====================================================

// ESP32 #1: 84:CC:A8:5C:8C:80
// ESP32 #2: 84:CC:A8:5D:0C:9C
#define DEVICE_ID 1   // Na segunda placa, trocar para 2

#if DEVICE_ID == 1
uint8_t macDestino[6] = {0x84, 0xCC, 0xA8, 0x5D, 0x0C, 0x9C};
const char* nomeDispositivo = "ESP32 #1";
#else
uint8_t macDestino[6] = {0x84, 0xCC, 0xA8, 0x5C, 0x8C, 0x80};
const char* nomeDispositivo = "ESP32 #2";
#endif

// =====================================================
// 2. PINOS E DISPLAY OLED - SPRINT 1
// =====================================================

#define OLED_SDA 5
#define OLED_SCL 4
#define OLED_ADDR 0x3C

#define PINO_ADC_BATERIA 34
#define PINO_LED 2
#define PINO_PTT 25

SSD1306Wire display(OLED_ADDR, OLED_SDA, OLED_SCL);

// =====================================================
// 3. MEDICAO DA BATERIA - ADC (SEM BLOQUEIO)
// =====================================================

const float R1 = 100000.0f;
const float R2 = 100000.0f;
const int N_AMOSTRAS = 32;

// Ajustar A_CAL e B_CAL comparando com multimetro.
const float A_CAL = 1.0000f;
const float B_CAL = 0.0000f;

uint32_t amostrasBat[N_AMOSTRAS] = {0};
uint32_t somaBat_mV = 0;
int indiceBat = 0;
int amostrasValidasBat = 0;
float tensaoBateriaAtual = 0.0f;

void atualizarBateria() {
  uint32_t leitura_mV = analogReadMilliVolts(PINO_ADC_BATERIA);

  if (amostrasValidasBat < N_AMOSTRAS) {
    amostrasBat[indiceBat] = leitura_mV;
    somaBat_mV += leitura_mV;
    amostrasValidasBat++;
  } else {
    somaBat_mV -= amostrasBat[indiceBat];
    amostrasBat[indiceBat] = leitura_mV;
    somaBat_mV += leitura_mV;
  }

  indiceBat = (indiceBat + 1) % N_AMOSTRAS;

  float vPino = (somaBat_mV / (float)amostrasValidasBat) / 1000.0f;
  float vBateria = vPino * ((R1 + R2) / R2);
  tensaoBateriaAtual = (A_CAL * vBateria) + B_CAL;
}

// =====================================================
// 4. BOTAO PTT (INTERRUPCAO + DEBOUNCE) - SPRINT 5
// =====================================================

const unsigned long DEBOUNCE_PTT_US = 50000; // 50 ms

volatile bool pttLocalPressionado = false;
volatile bool pttEstadoAlterado = false;
volatile uint32_t ultimaInterrupcaoPTT = 0;

bool pttRemotoPressionado = false;
unsigned long ultimoContatoRemoto = 0;
const unsigned long TIMEOUT_PTT_REMOTO_MS = 2500;

enum ModoRadio {
  MODO_LIVRE = 0,
  MODO_TX,
  MODO_RX
};

void IRAM_ATTR isrBotaoPTT() {
  uint32_t agoraUs = micros();
  if ((agoraUs - ultimaInterrupcaoPTT) >= DEBOUNCE_PTT_US) {
    ultimaInterrupcaoPTT = agoraUs;
    bool pressionado = (digitalRead(PINO_PTT) == LOW);
    if (pressionado != pttLocalPressionado) {
      pttLocalPressionado = pressionado;
      pttEstadoAlterado = true;
    }
  }
}

// Arbitragem anticolisao: DEVICE_ID == 1 tem prioridade se ambas apertarem juntas.
ModoRadio obterModoRadio() {
  bool local = pttLocalPressionado;
  bool remoto = pttRemotoPressionado;

#if DEVICE_ID == 1
  if (local) return MODO_TX;
  if (remoto) return MODO_RX;
  return MODO_LIVRE;
#else
  if (remoto) return MODO_RX; // Placa #1 tem prioridade
  if (local) return MODO_TX;
  return MODO_LIVRE;
#endif
}

const char* textoModoRadio(ModoRadio modo) {
  switch (modo) {
    case MODO_TX: return "FALANDO (TX)";
    case MODO_RX: return "ESCUTANDO (RX)";
    default:      return "LIVRE";
  }
}

// =====================================================
// 5. ESP-NOW - PING-PONG, RTT E TELEMETRIA - SPRINT 2
// =====================================================

enum TipoPacote : uint8_t {
  TIPO_PING = 1,
  TIPO_PONG = 2,
  TIPO_PTT  = 3
};

struct Telemetria {
  uint8_t tipo;
  uint8_t pttAtivo;
  uint32_t identificador;
  uint32_t contador;
  uint32_t timestampUs;
  float tensaoBateria;
  float rmsAudio;
  float ultimoRttMs;
};

Telemetria dadosRecebidos = {};
uint32_t contadorEnvio = 0;

volatile bool novoPacoteRecebido = false;
volatile bool precisaResponderPong = false;
bool jaRecebeuPacote = false;
volatile int rssiRecebido = -127;
float rttAtualMs = -1.0f;

unsigned long ultimoEnvioPing = 0;
unsigned long ultimoPisca = 0;
bool ledEstado = false;

void aoReceberDados(const esp_now_recv_info_t* info,
                    const uint8_t* data, int len) {
  if (len != sizeof(Telemetria)) return;

  memcpy(&dadosRecebidos, data, sizeof(Telemetria));

  if (info != nullptr && info->rx_ctrl != nullptr) {
    rssiRecebido = info->rx_ctrl->rssi;
  }

  if (dadosRecebidos.tipo == TIPO_PING) {
    precisaResponderPong = true;
  }

  novoPacoteRecebido = true;
}

bool iniciarESPNow() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);

  if (esp_now_init() != ESP_OK) {
    Serial.println("ERRO: nao foi possivel iniciar ESP-NOW.");
    return false;
  }

  esp_now_register_recv_cb(aoReceberDados);

  esp_now_peer_info_t peerInfo = {};
  memcpy(peerInfo.peer_addr, macDestino, 6);
  peerInfo.channel = 0;
  peerInfo.encrypt = false;

  esp_err_t resultado = esp_now_add_peer(&peerInfo);
  if (resultado != ESP_OK && resultado != ESP_ERR_ESPNOW_EXIST) {
    Serial.printf("ERRO ao cadastrar peer: %d\n", resultado);
    return false;
  }

  Serial.print("ESP-NOW pronto. Destino: ");
  for (int i = 0; i < 6; i++) {
    if (i) Serial.print(":");
    if (macDestino[i] < 16) Serial.print("0");
    Serial.print(macDestino[i], HEX);
  }
  Serial.println();

  return true;
}

void enviarPacote(TipoPacote tipo, uint32_t contador, uint32_t timestampUs,
                  float bateria, float rms) {
  Telemetria pacote;
  pacote.tipo = tipo;
  pacote.pttAtivo = pttLocalPressionado ? 1 : 0;
  pacote.identificador = DEVICE_ID;
  pacote.contador = contador;
  pacote.timestampUs = timestampUs;
  pacote.tensaoBateria = bateria;
  pacote.rmsAudio = rms;
  pacote.ultimoRttMs = rttAtualMs;

  esp_err_t resultado = esp_now_send(
    macDestino,
    (const uint8_t*)&pacote,
    sizeof(pacote)
  );

  if (resultado != ESP_OK) {
    Serial.printf("Falha ao enviar ESP-NOW: %d\n", resultado);
  }
}

// =====================================================
// 6. MICROFONE I2S (DRIVER NOVO) + DMA + RMS - SPRINT 3
// =====================================================

#define PIN_BCLK 18
#define PIN_WS   19
#define PIN_SD   23

const int SAMPLE_RATE = 16000;
const int TAMANHO_BUFFER = 128;

int32_t bufferI2S[TAMANHO_BUFFER];
float rmsAtual = 0.0f;
bool i2sPronto = false;

i2s_chan_handle_t rx_handle = NULL;

bool configurarI2SMicrofone() {
  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  chan_cfg.dma_desc_num = 4;
  chan_cfg.dma_frame_num = TAMANHO_BUFFER;

  esp_err_t erro = i2s_new_channel(&chan_cfg, NULL, &rx_handle);
  if (erro != ESP_OK) {
    Serial.printf("ERRO ao criar canal I2S: %d\n", erro);
    return false;
  }

  i2s_std_config_t std_cfg = {
    .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE),
    .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
    .gpio_cfg = {
      .mclk = I2S_GPIO_UNUSED,
      .bclk = (gpio_num_t)PIN_BCLK,
      .ws   = (gpio_num_t)PIN_WS,
      .dout = I2S_GPIO_UNUSED,
      .din  = (gpio_num_t)PIN_SD,
      .invert_flags = {
        .mclk_inv = false,
        .bclk_inv = false,
        .ws_inv   = false,
      },
    },
  };
  std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT; // INMP441 com L/R no GND

  erro = i2s_channel_init_std_mode(rx_handle, &std_cfg);
  if (erro != ESP_OK) {
    Serial.printf("ERRO ao inicializar modo STD I2S: %d\n", erro);
    i2s_del_channel(rx_handle);
    rx_handle = NULL;
    return false;
  }

  erro = i2s_channel_enable(rx_handle);
  if (erro != ESP_OK) {
    Serial.printf("ERRO ao habilitar canal I2S: %d\n", erro);
    i2s_del_channel(rx_handle);
    rx_handle = NULL;
    return false;
  }

  Serial.println("I2S (driver novo) configurado para receber audio.");
  return true;
}

float calcularRMS(int32_t* samples, int count) {
  if (count <= 0) return 0.0f;

  double soma = 0.0;
  double media = 0.0;

  for (int i = 0; i < count; i++) {
    int32_t amostra = samples[i] >> 14;
    media += amostra;
  }
  media /= count;

  for (int i = 0; i < count; i++) {
    double amostra = (double)(samples[i] >> 14) - media;
    soma += amostra * amostra;
  }

  return (float)sqrt(soma / count);
}

void atualizarLeituraAudio() {
  if (!i2sPronto || rx_handle == NULL) return;

  size_t bytesLidos = 0;
  esp_err_t resultado = i2s_channel_read(
    rx_handle,
    bufferI2S,
    sizeof(bufferI2S),
    &bytesLidos,
    10
  );

  if (resultado == ESP_OK && bytesLidos > 0) {
    int quantidade = bytesLidos / sizeof(int32_t);
    rmsAtual = calcularRMS(bufferI2S, quantidade);
  }
}

// =====================================================
// 7. INTERFACE OLED: LOGOS, ICONE SINAL, PAINEL E VU
// =====================================================

void desenharLogoFAM() {
  display.clear();
  display.setTextAlignment(TEXT_ALIGN_CENTER);
  display.setFont(ArialMT_Plain_24);
  display.drawString(64, 14, "FAM");
  display.setFont(ArialMT_Plain_10);
  display.drawString(64, 43, "Faculdade de Americana");
  display.display();
}

void desenharLogoSENAI() {
  display.clear();
  display.setTextAlignment(TEXT_ALIGN_CENTER);
  display.setFont(ArialMT_Plain_24);
  display.drawString(64, 14, "SENAI");
  display.setFont(ArialMT_Plain_10);
  display.drawString(64, 43, "Servico Nacional de");
  display.drawString(64, 54, "Aprendizagem Industrial");
  display.display();
}

void desenharIconeSinal(int x, int y, int rssi, bool conectado) {
  int barras = 0;
  if (conectado) {
    if (rssi >= -60)      barras = 4;
    else if (rssi >= -70) barras = 3;
    else if (rssi >= -80) barras = 2;
    else if (rssi >= -90) barras = 1;
  }

  const int larguraBarra = 3;
  const int espaco = 2;
  const int alturaMax = 12;

  for (int i = 0; i < 4; i++) {
    int altura = (i + 1) * 3; // 3, 6, 9, 12 px
    int bx = x + i * (larguraBarra + espaco);
    int by = y + (alturaMax - altura);

    if (i < barras) {
      display.fillRect(bx, by, larguraBarra, altura);
    } else {
      display.drawRect(bx, by, larguraBarra, altura);
    }
  }
}

void desenharPainel(float bateria) {
  ModoRadio modo = obterModoRadio();

  display.clear();
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.setFont(ArialMT_Plain_10);

  // Linha 0: Nome da placa + icone de sinal (4 barras)
  display.drawString(0, 0, nomeDispositivo);
  desenharIconeSinal(108, 0, rssiRecebido, jaRecebeuPacote);

  // Linha 1: Status PTT
  display.drawString(0, 13, textoModoRadio(modo));

  // Linha 2: Bateria
  display.drawString(0, 26, "Bat: " + String(bateria, 2) + " V");

  // Linha 3: Envios e Recebidos
  String recStr = jaRecebeuPacote ? String(dadosRecebidos.contador) : "--";
  display.drawString(0, 39, "Env:" + String(contadorEnvio) + "  Rec:" + recStr);

  // Linha 4: RTT e RSSI numerico
  String rttStr = (rttAtualMs >= 0.0f) ? (String(rttAtualMs, 1) + "ms") : "--";
  String rssiStr = jaRecebeuPacote ? (String((int)rssiRecebido) + "dBm") : "--";
  display.drawString(0, 52, "RTT:" + rttStr + " " + rssiStr);

  display.display();
}

void desenharVUMeter(float rms, float bateria) {
  ModoRadio modo = obterModoRadio();
  const float RMS_MAXIMO = 5000.0f;
  int largura = (int)(rms * 128.0f / RMS_MAXIMO);
  largura = constrain(largura, 0, 128);

  display.clear();
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.setFont(ArialMT_Plain_10);

  display.drawString(0, 0, textoModoRadio(modo));
  desenharIconeSinal(108, 0, rssiRecebido, jaRecebeuPacote);

  display.drawRect(0, 18, 128, 14);
  if (largura > 0) {
    display.fillRect(0, 18, largura, 14);
  }

  display.drawString(0, 38, "RMS: " + String(rms, 1));
  display.drawString(0, 52, "Bat: " + String(bateria, 2) + " V");

  display.display();
}

void atualizarDisplay(float bateria) {
  static unsigned long inicio = millis();
  static unsigned long ultimaTela = 0;
  static uint8_t pagina = 0;

  unsigned long agora = millis();

  // Logos nos primeiros 10 segundos
  if (agora - inicio < 10000) {
    if (agora - ultimaTela >= 5000 || ultimaTela == 0) {
      ultimaTela = agora;
      if (pagina == 0) desenharLogoFAM();
      else desenharLogoSENAI();
      pagina = 1 - pagina;
    }
    return;
  }

  // Se PTT estiver ativo (TX ou RX), fixa no VU-Meter em tempo real
  if (obterModoRadio() != MODO_LIVRE) {
    desenharVUMeter(rmsAtual, bateria);
    return;
  }

  // Em modo livre, alterna entre Painel e VU-Meter a cada 1,5 s
  if (agora - ultimaTela >= 1500) {
    ultimaTela = agora;
    if (pagina == 0) desenharPainel(bateria);
    else desenharVUMeter(rmsAtual, bateria);
    pagina = 1 - pagina;
  }
}

// =====================================================
// 8. SETUP
// =====================================================

void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PINO_LED, OUTPUT);
  digitalWrite(PINO_LED, LOW);

  // Botao PTT com pull-up interno e interrupcao nas duas bordas
  pinMode(PINO_PTT, INPUT_PULLUP);
  pttLocalPressionado = (digitalRead(PINO_PTT) == LOW);
  attachInterrupt(digitalPinToInterrupt(PINO_PTT), isrBotaoPTT, CHANGE);

  // Display OLED via I2C
  display.init();
  display.flipScreenVertically();
  display.clear();
  display.drawString(0, 0, "Iniciando sistema...");
  display.display();

  // ADC da bateria
  analogReadResolution(12);
  analogSetPinAttenuation(PINO_ADC_BATERIA, ADC_11db);
  pinMode(PINO_ADC_BATERIA, INPUT);
  atualizarBateria();

  // Inicializa I2S e ESP-NOW
  i2sPronto = configurarI2SMicrofone();
  bool radioPronto = iniciarESPNow();

  Serial.println("--------------------------------");
  Serial.println("Projeto integrado ESP32");
  Serial.println(nomeDispositivo);
  Serial.printf("I2S: %s\n", i2sPronto ? "OK" : "FALHA");
  Serial.printf("ESP-NOW: %s\n", radioPronto ? "OK" : "FALHA");
  Serial.println("--------------------------------");
}

// =====================================================
// 9. LOOP PRINCIPAL
// =====================================================

void loop() {
  static unsigned long ultimaAmostraBat = 0;
  static unsigned long ultimoLogSerial = 0;
  static unsigned long ultimaAtualizacaoTela = 0;

  unsigned long agora = millis();

  // 1. Amostra bateria a cada 30 ms sem bloquear o loop
  if (agora - ultimaAmostraBat >= 30) {
    ultimaAmostraBat = agora;
    atualizarBateria();
  }

  // 2. Leitura de audio I2S + calculo RMS
  atualizarLeituraAudio();

  // 3. Se o botao PTT mudou de estado, avisa a outra placa imediatamente
  if (pttEstadoAlterado) {
    pttEstadoAlterado = false;
    enviarPacote(TIPO_PTT, contadorEnvio, micros(), tensaoBateriaAtual, rmsAtual);
    Serial.printf("PTT local: %s | Modo: %s\n",
                  pttLocalPressionado ? "PRESSIONADO" : "SOLTO",
                  textoModoRadio(obterModoRadio()));
  }

  // 4. Placa #1 inicia o PING a cada 1 segundo
#if DEVICE_ID == 1
  if (agora - ultimoEnvioPing >= 1000) {
    ultimoEnvioPing = agora;
    contadorEnvio++;
    enviarPacote(TIPO_PING, contadorEnvio, micros(), tensaoBateriaAtual, rmsAtual);
  }
#endif

  // 5. Placa #2 responde PONG imediatamente ao receber PING
  if (precisaResponderPong) {
    precisaResponderPong = false;
    contadorEnvio++;
    enviarPacote(TIPO_PONG, dadosRecebidos.contador, dadosRecebidos.timestampUs,
                 tensaoBateriaAtual, rmsAtual);
  }

  // 6. Processa pacote recebido
  if (novoPacoteRecebido) {
    novoPacoteRecebido = false;
    jaRecebeuPacote = true;
    ultimoContatoRemoto = agora;
    pttRemotoPressionado = (dadosRecebidos.pttAtivo == 1);

    if (dadosRecebidos.tipo == TIPO_PONG && dadosRecebidos.contador == contadorEnvio) {
      rttAtualMs = (micros() - dadosRecebidos.timestampUs) / 1000.0f;
    } else if (dadosRecebidos.tipo == TIPO_PING) {
      rttAtualMs = dadosRecebidos.ultimoRttMs;
    }

    digitalWrite(PINO_LED, HIGH);
    ultimoPisca = agora;
    ledEstado = true;
  }

  // Timeout de seguranca caso a outra placa perca sinal segurando o PTT
  if (pttRemotoPressionado && (agora - ultimoContatoRemoto >= TIMEOUT_PTT_REMOTO_MS)) {
    pttRemotoPressionado = false;
  }

  // Apaga o LED apos 100 ms
  if (ledEstado && (agora - ultimoPisca >= 100)) {
    digitalWrite(PINO_LED, LOW);
    ledEstado = false;
  }

  // Log periodico na Serial (1 s)
  if (agora - ultimoLogSerial >= 1000) {
    ultimoLogSerial = agora;
    Serial.printf("[%s] Bat: %.2f V | RMS: %.1f | RTT: %.1f ms | RSSI: %d dBm\n",
                  textoModoRadio(obterModoRadio()),
                  tensaoBateriaAtual,
                  rmsAtual,
                  rttAtualMs,
                  (int)rssiRecebido);
  }

  // Atualiza display a cada 100 ms
  if (agora - ultimaAtualizacaoTela >= 100) {
    ultimaAtualizacaoTela = agora;
    atualizarDisplay(tensaoBateriaAtual);
  }
}
