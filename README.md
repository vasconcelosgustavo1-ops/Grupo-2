/*
  PROJETO INTEGRADO ESP32 - GRUPO 2 (FAM / SENAI)
  Walkie Talkie over ESP-NOW (WTOE) - Base Autoral Evoluida (Anexo E)

  Sprint 1: OLED SSD1306Wire (I2C), icones, bateria 100k/100k + media movel (32).
  Sprint 2: MAC, ESP-NOW, callbacks TX/RX, telemetria, PING/PONG (RTT) e RSSI em barras.
  Sprint 3: Microfone INMP441 via I2S RX (driver i2s_std.h Core 3.x), RMS e VU-Meter.
  Sprint 4: Removida do escopo (sem amplificador MAX98357A / alto-falante).
  Sprint 5: Botao PTT com interrupcao (ISR) + debounce, controle TX/RX e status no OLED.

  Bibliotecas necessarias:
    - ThingPulse ESP8266 and ESP32 OLED driver for SSD1306 displays (SSD1306Wire)
    - Arduino-ESP32 Core 3.x

  INSTRUCOES DE GRAVACAO:
    - Placa #1: manter #define DEVICE_ID 1
    - Placa #2: alterar para #define DEVICE_ID 2
*/

#include <Arduino.h>
#include <Wire.h>
#include "SSD1306Wire.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include "driver/i2s_std.h"
#include <math.h>
#include <string.h>

// =====================================================
// 1. IDENTIFICACAO DA PLACA E MACS REAIS DO GRUPO 2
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
// 2. PINOS E HARDWARE (PADRAO GRUPO 2)
// =====================================================
#define OLED_SDA         5
#define OLED_SCL         4
#define OLED_ADDR        0x3C

#define PINO_ADC_BATERIA 34
#define PINO_LED         2
#define PINO_PTT         25   // Botao PTT entre GPIO 25 e GND (INPUT_PULLUP)

#define PIN_BCLK         18
#define PIN_WS           19
#define PIN_SD           23

SSD1306Wire display(OLED_ADDR, OLED_SDA, OLED_SCL);

// =====================================================
// 3. BATERIA - DIVISOR 100k/100k E MEDIA MOVEL (SPRINT 1)
// =====================================================
const float R1 = 100000.0f;
const float R2 = 100000.0f;
const int N_AMOSTRAS = 32;

// Ajustar apos comparacao com multimetro na bancada
const float A_CAL = 1.0000f;
const float B_CAL = 0.0000f;
const float BAT_MIN = 3.00f;  // 0% bateria 18650
const float BAT_MAX = 4.20f;  // 100% bateria 18650

uint32_t bufferBat[N_AMOSTRAS] = {};
uint64_t somaBat = 0;
uint8_t indiceBat = 0;
float tensaoBateria = 0.0f;

void iniciarMediaMovelBateria() {
  somaBat = 0;
  indiceBat = 0;
  for (int i = 0; i < N_AMOSTRAS; i++) {
    bufferBat[i] = analogReadMilliVolts(PINO_ADC_BATERIA);
    somaBat += bufferBat[i];
    delay(2);
  }
}

float lerTensaoBateria() {
  somaBat -= bufferBat[indiceBat];
  bufferBat[indiceBat] = analogReadMilliVolts(PINO_ADC_BATERIA);
  somaBat += bufferBat[indiceBat];
  indiceBat = (indiceBat + 1) % N_AMOSTRAS;

  float vPino = (somaBat / (float)N_AMOSTRAS) / 1000.0f;
  float vBateria = vPino * ((R1 + R2) / R2);
  return (A_CAL * vBateria) + B_CAL;
}

int calcularPercentualBateria(float volts) {
  float pct = 100.0f * (volts - BAT_MIN) / (BAT_MAX - BAT_MIN);
  return constrain((int)lroundf(pct), 0, 100);
}

// =====================================================
// 4. PROTOCOLO ESP-NOW - TELEMETRIA, PING/PONG E PTT
// =====================================================
enum TipoPacote : uint8_t {
  PACOTE_TELEMETRIA = 1,
  PACOTE_PING       = 2,
  PACOTE_PONG       = 3,
  PACOTE_PTT_ON     = 4,
  PACOTE_PTT_OFF    = 5
};

struct __attribute__((packed)) PacoteRede {
  uint8_t tipo;
  uint8_t identificador;
  uint32_t contador;
  uint32_t timestamp;
  float tensaoBateria;
  float rmsAudio;
};

PacoteRede ultimoPacoteRecebido = {};
uint32_t contadorEnvio = 0;

// Separacao entre evento novo (piscar LED/Serial) e historico (OLED)
volatile bool novoPacoteEvento = false;
volatile bool jaRecebeuPacote = false;
volatile int rssiRecebido = -100;
volatile unsigned long ultimoContatoMs = 0;

// Controle Ping-Pong / RTT
volatile bool pongPendente = false;
PacoteRede dadosPongPendente = {};
uint32_t seqUltimoPing = 0;
uint32_t rttMs = 0;
uint32_t falhasEnvio = 0;
bool radioPronto = false;

// Controle PTT (Sprint 5)
volatile bool isrPttAcionada = false;
bool estadoBotaoPtt = false;
bool pttLocal = false;
volatile bool pttRemoto = false;
volatile unsigned long ultimoPttRemotoMs = 0;
unsigned long ultimoDebounceMs = 0;
const unsigned long DEBOUNCE_PTT_MS = 40;

void IRAM_ATTR isrBotaoPTT() {
  isrPttAcionada = true;
}

// Callback de envio (compativel com Arduino-ESP32 Core 3.x)
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 5, 0)
void aoEnviarDados(const wifi_tx_info_t* info, esp_now_send_status_t status) {
#else
void aoEnviarDados(const uint8_t* mac_addr, esp_now_send_status_t status) {
#endif
  if (status != ESP_NOW_SEND_SUCCESS) {
    falhasEnvio++;
  }
}

// Callback de recepcao
void aoReceberDados(const esp_now_recv_info_t* info, const uint8_t* data, int len) {
  if (!info || !data || len != (int)sizeof(PacoteRede)) return;
  if (memcmp(info->src_addr, macDestino, 6) != 0) return;

  PacoteRede p;
  memcpy(&p, data, sizeof(PacoteRede));

  if (info->rx_ctrl != nullptr) {
    rssiRecebido = info->rx_ctrl->rssi;
  }
  ultimoContatoMs = millis();
  jaRecebeuPacote = true;

  if (p.tipo == PACOTE_PING) {
    dadosPongPendente = p;
    pongPendente = true;
  } else if (p.tipo == PACOTE_PONG) {
    if (p.contador == seqUltimoPing) {
      rttMs = millis() - p.timestamp;
    }
  } else if (p.tipo == PACOTE_PTT_ON) {
    pttRemoto = true;
    ultimoPttRemotoMs = millis();
  } else if (p.tipo == PACOTE_PTT_OFF) {
    pttRemoto = false;
  }

  ultimoPacoteRecebido = p;
  novoPacoteEvento = true;
}

bool iniciarESPNow() {
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  WiFi.setSleep(false);

  Serial.print("MAC deste ESP32: ");
  Serial.println(WiFi.macAddress());

  if (esp_now_init() != ESP_OK) {
    Serial.println("ERRO: nao foi possivel iniciar ESP-NOW.");
    return false;
  }

  esp_now_register_send_cb(aoEnviarDados);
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

  Serial.println("ESP-NOW inicializado com sucesso.");
  return true;
}

bool enviarPacote(uint8_t tipo, uint32_t seqPersonalizada = 0, uint32_t tsPersonalizado = 0) {
  if (!radioPronto) return false;

  PacoteRede pacote = {};
  pacote.tipo = tipo;
  pacote.identificador = DEVICE_ID;
  pacote.tensaoBateria = tensaoBateria;
  pacote.rmsAudio = 0.0f;

  if (tipo == PACOTE_PONG) {
    pacote.contador = seqPersonalizada;
    pacote.timestamp = tsPersonalizado;
  } else {
    pacote.contador = ++contadorEnvio;
    pacote.timestamp = millis();
    if (tipo == PACOTE_PING) {
      seqUltimoPing = pacote.contador;
    }
  }

  esp_err_t res = esp_now_send(macDestino, (const uint8_t*)&pacote, sizeof(pacote));
  return (res == ESP_OK);
}

// =====================================================
// 5. MICROFONE I2S (INMP441) + RMS (SPRINT 3 - CORE 3.x)
// =====================================================
const int SAMPLE_RATE = 16000;
const int TAMANHO_BUFFER = 128;
int32_t bufferI2S[TAMANHO_BUFFER];
float rmsAtual = 0.0f;
bool i2sPronto = false;
i2s_chan_handle_t rxHandle = nullptr;

bool configurarI2SMicrofone() {
  i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
  if (i2s_new_channel(&chan_cfg, nullptr, &rxHandle) != ESP_OK) {
    Serial.println("ERRO ao criar canal I2S RX.");
    return false;
  }

  i2s_std_config_t std_cfg = {};
  std_cfg.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(SAMPLE_RATE);
  std_cfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
    I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO
  );
  std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT; // Pino L/R do INMP441 no GND
  std_cfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
  std_cfg.gpio_cfg.bclk = (gpio_num_t)PIN_BCLK;
  std_cfg.gpio_cfg.ws   = (gpio_num_t)PIN_WS;
  std_cfg.gpio_cfg.dout = I2S_GPIO_UNUSED;
  std_cfg.gpio_cfg.din  = (gpio_num_t)PIN_SD;

  if (i2s_channel_init_std_mode(rxHandle, &std_cfg) != ESP_OK) {
    Serial.println("ERRO ao configurar modo STD do I2S.");
    return false;
  }
  if (i2s_channel_enable(rxHandle) != ESP_OK) {
    Serial.println("ERRO ao habilitar canal I2S.");
    return false;
  }

  Serial.println("I2S RX (i2s_std.h) configurado: 16kHz / 32 bits.");
  return true;
}

// Calcula RMS removendo o offset medio do bloco (logica original Grupo 2)
float calcularRMS(int32_t* samples, int count) {
  if (count <= 0) return 0.0f;

  double media = 0.0;
  for (int i = 0; i < count; i++) {
    media += (samples[i] >> 14);
  }
  media /= count;

  double soma = 0.0;
  for (int i = 0; i < count; i++) {
    double amostra = (double)(samples[i] >> 14) - media;
    soma += amostra * amostra;
  }
  return (float)sqrt(soma / count);
}

void atualizarLeituraAudio() {
  if (!i2sPronto || !rxHandle) return;

  size_t bytesLidos = 0;
  esp_err_t res = i2s_channel_read(
    rxHandle, bufferI2S, sizeof(bufferI2S), &bytesLidos, pdMS_TO_TICKS(10)
  );
  if (res == ESP_OK && bytesLidos > 0) {
    int quantidade = bytesLidos / sizeof(int32_t);
    rmsAtual = calcularRMS(bufferI2S, quantidade);
  }
}

// =====================================================
// 6. INTERFACE OLED E ICONES (SSD1306Wire)
// =====================================================
bool radioOnline() {
  return radioPronto && jaRecebeuPacote && (millis() - ultimoContatoMs < 4000);
}

void desenharIconeBateria(int x, int y, int percentual) {
  display.drawRect(x, y, 18, 9);
  display.fillRect(x + 18, y + 2, 2, 5);
  int largura = map(constrain(percentual, 0, 100), 0, 100, 0, 14);
  if (largura > 0) {
    display.fillRect(x + 2, y + 2, largura, 5);
  }
}

void desenharIconeSinal(int x, int y, int rssi, bool online) {
  int barras = 0;
  if (online) {
    if (rssi >= -55) barras = 4;
    else if (rssi >= -65) barras = 3;
    else if (rssi >= -75) barras = 2;
    else if (rssi >= -85) barras = 1;
  }
  for (int i = 0; i < 4; i++) {
    int h = 3 + (i * 2);
    int py = y + 9 - h;
    if (i < barras) display.fillRect(x + i * 4, py, 3, h);
    else display.drawRect(x + i * 4, py, 3, h);
  }
}

void desenharIconeMicrofone(int x, int y) {
  display.fillRect(x + 2, y, 5, 6);
  display.drawHorizontalLine(x + 1, y + 7, 7);
  display.drawVerticalLine(x + 4, y + 7, 3);
  display.drawHorizontalLine(x + 2, y + 10, 5);
}

void desenharLogoFAM() {
  display.clear();
  display.setTextAlignment(TEXT_ALIGN_CENTER);
  display.setFont(ArialMT_Plain_24);
  display.drawString(64, 10, "FAM");
  display.setFont(ArialMT_Plain_10);
  display.drawString(64, 40, "Faculdade de Americana");
  display.display();
}

void desenharLogoSENAI() {
  display.clear();
  display.setTextAlignment(TEXT_ALIGN_CENTER);
  display.setFont(ArialMT_Plain_24);
  display.drawString(64, 8, "SENAI");
  display.setFont(ArialMT_Plain_10);
  display.drawString(64, 38, "Servico Nacional de");
  display.drawString(64, 50, "Aprendizagem Industrial");
  display.display();
}

void desenharTelaPrincipal() {
  bool online = radioOnline();
  int pctBat = calcularPercentualBateria(tensaoBateria);

  display.clear();
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.setFont(ArialMT_Plain_10);

  // Barra superior: Microfone | Nome | Sinal | Bateria
  desenharIconeMicrofone(0, 0);
  display.drawString(12, 0, nomeDispositivo);
  desenharIconeSinal(82, 0, rssiRecebido, online);
  desenharIconeBateria(106, 0, pctBat);

  // Status PTT / Radio (Sprint 5)
  if (pttLocal) {
    display.drawString(0, 14, "STATUS: FALANDO (TX)");
  } else if (pttRemoto && online) {
    display.drawString(0, 14, "STATUS: ESCUTANDO (RX)");
  } else {
    display.drawString(0, 14, online ? "STATUS: ONLINE" : "STATUS: AGUARDANDO");
  }

  // Bateria e Telemetria (sem cortar na borda de 64px)
  display.drawString(0, 26, "Bat: " + String(tensaoBateria, 2) + "V (" + String(pctBat) + "%)");

  if (online) {
    display.drawString(0, 38, "Rx:#" + String(ultimoPacoteRecebido.contador) +
                              " RTT:" + String(rttMs) + "ms");
  } else {
    display.drawString(0, 38, "Rx: --  RTT: --");
  }

  // Barra VU-Meter na base (y=52 ate y=62)
  const float RMS_MAXIMO = 5000.0f;
  int larguraVU = constrain((int)(rmsAtual * 124.0f / RMS_MAXIMO), 0, 124);
  display.drawRect(0, 52, 128, 10);
  if (larguraVU > 0) {
    display.fillRect(2, 54, larguraVU, 6);
  }

  display.display();
}

// =====================================================
// 7. LOGICA DO BOTAO PTT (SPRINT 5)
// =====================================================
void atualizarPTT() {
  unsigned long agora = millis();

  if (isrPttAcionada) {
    isrPttAcionada = false;
    ultimoDebounceMs = agora;
  }

  if (agora - ultimoDebounceMs >= DEBOUNCE_PTT_MS) {
    bool pressionado = (digitalRead(PINO_PTT) == LOW);
    if (pressionado != estadoBotaoPtt) {
      estadoBotaoPtt = pressionado;
      Serial.println(pressionado ? "PTT PRESSIONADO" : "PTT LIBERADO");
    }
  }

  // Anti-colisao: se ambos apertarem juntos, DEVICE_ID 1 tem prioridade
  bool possoFalar = estadoBotaoPtt && (!pttRemoto || DEVICE_ID == 1);
  if (possoFalar != pttLocal) {
    pttLocal = possoFalar;
    digitalWrite(PINO_LED, pttLocal ? HIGH : LOW);
    enviarPacote(pttLocal ? PACOTE_PTT_ON : PACOTE_PTT_OFF);
  }

  // Timeout de seguranca caso PACOTE_PTT_OFF se perca no ar
  if (pttRemoto && (agora - ultimoPttRemotoMs > 2000)) {
    pttRemoto = false;
  }
}

// =====================================================
// 8. SETUP E LOOP PRINCIPAL
// =====================================================
void setup() {
  Serial.begin(115200);
  delay(300);

  pinMode(PINO_LED, OUTPUT);
  digitalWrite(PINO_LED, LOW);

  pinMode(PINO_PTT, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PINO_PTT), isrBotaoPTT, CHANGE);

  // Display OLED
  display.init();
  display.flipScreenVertically();
  display.clear();
  display.setTextAlignment(TEXT_ALIGN_CENTER);
  display.setFont(ArialMT_Plain_16);
  display.drawString(64, 24, "Sistema Pronto");
  display.display();
  delay(1000);

  // ADC Bateria
  analogReadResolution(12);
  analogSetPinAttenuation(PINO_ADC_BATERIA, ADC_11db);
  iniciarMediaMovelBateria();
  tensaoBateria = lerTensaoBateria();

  // I2S e ESP-NOW
  i2sPronto = configurarI2SMicrofone();
  radioPronto = iniciarESPNow();

  Serial.println("====================================");
  Serial.println("Sistema Pronto! - Projeto Grupo 2");
  Serial.println(nomeDispositivo);
  Serial.printf("I2S: %s | ESP-NOW: %s\n", i2sPronto ? "OK" : "FALHA",
                                         radioPronto ? "OK" : "FALHA");
  Serial.println("====================================");
}

void loop() {
  static unsigned long inicioMs = millis();
  static unsigned long ultimaBatMs = 0;
  static unsigned long ultimoPingMs = 0;
  static unsigned long ultimoHeartbeatPttMs = 0;
  static unsigned long ultimaTelaMs = 0;
  static unsigned long ultimoPiscaMs = 0;
  static bool ledPiscando = false;

  unsigned long agora = millis();

  // 1. Atualiza PTT e le audio I2S
  atualizarPTT();
  atualizarLeituraAudio();

  // 2. Responde PONG imediatamente se recebeu PING
  if (pongPendente) {
    pongPendente = false;
    enviarPacote(PACOTE_PONG, dadosPongPendente.contador, dadosPongPendente.timestamp);
  }

  // 3. Mantem PTT_ON vivo enquanto segura o botao (heartbeat 800 ms)
  if (pttLocal && (agora - ultimoHeartbeatPttMs >= 800)) {
    ultimoHeartbeatPttMs = agora;
    enviarPacote(PACOTE_PTT_ON);
  }

  // 4. Envia PING a cada 1 segundo quando canal esta livre
  if (!pttLocal && !pttRemoto && (agora - ultimoPingMs >= 1000)) {
    ultimoPingMs = agora;
    enviarPacote(PACOTE_PING);
  }

  // 5. Atualiza media movel da bateria a cada 250 ms
  if (agora - ultimaBatMs >= 250) {
    ultimaBatMs = agora;
    tensaoBateria = lerTensaoBateria();
  }

  // 6. Sinaliza chegada de pacote no LED (quando nao esta em TX) e Serial
  if (novoPacoteEvento) {
    novoPacoteEvento = false;
    if (!pttLocal) {
      digitalWrite(PINO_LED, HIGH);
      ultimoPiscaMs = agora;
      ledPiscando = true;
    }
    Serial.printf("RX Disp #%u | Tipo:%u | Seq:%lu | Bat:%.2fV | RSSI:%ddBm | RTT:%lums\n",
                  ultimoPacoteRecebido.identificador,
                  ultimoPacoteRecebido.tipo,
                  (unsigned long)ultimoPacoteRecebido.contador,
                  ultimoPacoteRecebido.tensaoBateria,
                  (int)rssiRecebido,
                  (unsigned long)rttMs);
  }
  if (ledPiscando && !pttLocal && (agora - ultimoPiscaMs >= 100)) {
    digitalWrite(PINO_LED, LOW);
    ledPiscando = false;
  }

  // 7. Telas de abertura FAM/SENAI nos primeiros 6s; depois tela principal
  if (agora - ultimaTelaMs >= 150) {
    ultimaTelaMs = agora;
    if (agora - inicioMs < 3000) {
      desenharLogoFAM();
    } else if (agora - inicioMs < 6000) {
      desenharLogoSENAI();
    } else {
      desenharTelaPrincipal();
    }
  }
}
