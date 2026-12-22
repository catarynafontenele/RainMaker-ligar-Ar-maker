#include "RMaker.h"
#include "WiFi.h"
#include "WiFiProv.h"
#include "AppInsights.h"
#include <Arduino.h>
#include <IRremoteESP8266.h>
#include <IRsend.h>
#include <DHT.h>

// ---------------- CONFIGURAÇÕES RAINMAKER ----------------
const char *service_name = "PROV_AR_LAB01";
const char *pop = "abcd1234";

// ---------------- PINOS (FRANZININHO WIFI LAB01) ----------------
static int gpio_0          = 0;   // Botão BOOT da placa (reset Wi-Fi/fábrica)
const uint16_t PINO_EMISSOR = 18; // Módulo emissor IR
const uint8_t PINO_BOTAO_OFF = 5; // Botão físico OFF
const uint8_t PINO_BOTAO_ON  = 4; // Botão físico ON
const uint8_t PINO_DHT       = 15; // Sensor DHT11 no IO15

// ---------------- SENSOR DHT11 ----------------
#define DHTTYPE DHT11
DHT dht(PINO_DHT, DHTTYPE);

unsigned long ultimaLeituraDHT = 0;
const unsigned long INTERVALO_DHT_MS = 5000; // Lê e envia a cada 5 segundos

// ---------------- SINAIS INFRAVERMELHOS ----------------
const uint8_t FREQUENCIA_IR = 38;

// OFF
const uint16_t sinalOff[] = {
  8958, 4526,  490, 1750,  518, 1726,  518, 562,  546, 562,  546, 562,  546, 562,  546, 1724,  518, 1724,  520, 588,  
  520, 588,  518, 588,  520, 562,  522, 612,  572, 536,  572, 1724,  434, 698,  406, 652,  456, 702,  404, 704,  432, 
  650,  436, 698,  412, 1806,  510, 1734,  438, 1804,  438, 670,  510, 596,  510, 598,  512, 596,  512, 596,  516, 592,  
  516, 590,  518, 590,  514, 594,  442, 640,  492, 640,  444, 640,  466, 640,  470, 638,  468, 1776,  466, 642,  468, 640,  
  468, 640,  466, 642,  466, 642,  466, 640,  466, 640,  468, 642,  466, 640,  468, 640,  468, 640,  468, 640,  542, 566,  
  466, 640,  568, 1674,  544, 562,  544, 564,  544, 564,  544, 564,  542, 564,  518, 590,  520, 588,  518, 590,  568, 540,  
  566, 538,  596, 514,  592, 514,  516, 616,  594, 488,  592, 540,  494, 614,  490, 618,  516, 590,  516, 590,  492, 616,  
  594, 514,  490, 616,  514, 592,  490, 592,  618, 514,  592, 492,  538, 592,  516, 592,  490, 618,  514, 592,  490, 618,  
  490, 618,  488, 618,  490, 618,  490, 1752,  488, 620,  488, 1754,  490, 616,  490, 616,  492, 616,  490, 592,  514, 618,  
  488, 618,  490, 616,  490, 616,  490, 1754,  488, 620,  462, 644,  488, 1754,  488, 620,  486
};
const uint16_t tamanhoOff = sizeof(sinalOff) / sizeof(sinalOff[0]);

// ON
const uint16_t sinalOn[] = {
  8912, 4576,  468, 1776,  466, 1776,  468, 666,  440, 668,  442, 666,  440, 668,  440, 1776,  468, 1776,  468, 666,  440, 642,  
  464, 668,  440, 666,  440, 668,  440, 668,  440, 1774,  470, 666,  440, 668,  440, 666,  442, 668,  440, 666,  440, 668,  440,
  1776,  466, 1776,  466, 1776,  468, 668,  440, 668,  464, 644,  440, 668,  440, 668,  464, 644,  464, 644,  440, 668,  440, 668, 
  440, 668,  440, 668,  440, 668,  440, 668,  440, 668,  464, 1754,  466, 666,  442, 668,  440, 666,  440, 668,  440, 642,  466, 668, 
  440, 668,  440, 642,  466, 644,  462, 668,  440, 666,  442, 666,  440, 666,  442, 642,  466, 1776,  466, 642,  466, 642,  466, 644, 
  464, 642,  464, 642,  466, 642,  464, 644,  464, 642,  466, 642,  466, 642,  466, 642,  466, 642,  466, 668,  464, 642,  440, 642,  466,
  642,  464, 642,  466, 642,  464, 642,  466, 644,  464, 666,  440, 666,  440, 642,  466, 1774,  468, 668,  440, 642,  466, 642,  466, 642,
  464, 642,  466, 642,  466, 640,  466, 642,  464, 644,  464, 668,  440, 1752,  490, 668,  440, 1776, 466, 644,  464, 644,  462, 668,  440, 642, 
  466, 642,  466, 668,  514, 594,  440, 668,  440, 1752,  490, 668,  514, 1702,  540, 1704,  538, 568,  540
};
const uint16_t tamanhoOn = sizeof(sinalOn) / sizeof(sinalOn[0]);

IRsend emissor(PINO_EMISSOR);

// ---------------- DISPOSITIVOS RAINMAKER ----------------
static Switch *switch_on  = NULL;
static Switch *switch_off = NULL;
static TemperatureSensor *sensor_temp = NULL;

// ---------------- DEBOUNCE BOTÕES FÍSICOS ----------------
const unsigned long TEMPO_DEBOUNCE = 40;

struct Botao {
  uint8_t pino;
  bool ultimaLeitura;
  bool estadoEstavel;
  unsigned long ultimoTempo;
  const char* nome;
  const uint16_t* sinal;
  uint16_t tamanho;
};

Botao botoes[] = {
  { PINO_BOTAO_OFF, HIGH, HIGH, 0, "OFF", sinalOff, tamanhoOff },
  { PINO_BOTAO_ON,  HIGH, HIGH, 0, "ON",  sinalOn,  tamanhoOn  }
};
const uint8_t TOTAL_BOTOES = sizeof(botoes) / sizeof(botoes[0]);

// ---------------- TRANSMISSÃO IR ----------------
void transmitirSinal(const char* nome, const uint16_t* sinal, uint16_t tamanho) {
  Serial.print("Transmitindo comando ");
  Serial.println(nome);
  emissor.sendRaw(sinal, tamanho, FREQUENCIA_IR);
  Serial.println("Transmissao finalizada!");
}

// ---------------- EVENTOS DE PROVISIONAMENTO ----------------
void sysProvEvent(arduino_event_t *sys_event) {
  switch (sys_event->event_id) {
    case ARDUINO_EVENT_PROV_START:
#if CONFIG_IDF_TARGET_ESP32S2
      Serial.printf("\nProvisioning iniciado: \"%s\" | PoP: \"%s\" (SoftAP)\n", service_name, pop);
      printQR(service_name, pop, "softap");
#else
      Serial.printf("\nProvisioning iniciado: \"%s\" | PoP: \"%s\" (BLE)\n", service_name, pop);
      printQR(service_name, pop, "ble");
#endif
      break;
    case ARDUINO_EVENT_PROV_INIT:
      wifi_prov_mgr_disable_auto_stop(10000);
      break;
    case ARDUINO_EVENT_PROV_CRED_SUCCESS:
      wifi_prov_mgr_stop_provisioning();
      break;
    default:
      break;
  }
}

// ---------------- CALLBACK DOS BOTÕES NO RAINMAKER ----------------
void write_callback(Device *device, Param *param, const param_val_t val,
                    void *priv_data, write_ctx_t *ctx) {
  const char *device_name = device->getDeviceName();
  const char *param_name  = param->getParamName();

  if (strcmp(param_name, "Power") == 0) {
    Serial.printf("App RainMaker -> %s: %s\n", device_name, val.val.b ? "true" : "false");

    if (strcmp(device_name, "Ligar Ar (ON)") == 0) {
      if (val.val.b) {
        transmitirSinal("ON", sinalOn, tamanhoOn);
      }
      // Volta o botão para false para funcionar como um botão de pulso (trigger)
      param->updateAndReport(value(false));
    } 
    else if (strcmp(device_name, "Desligar Ar (OFF)") == 0) {
      if (val.val.b) {
        transmitirSinal("OFF", sinalOff, tamanhoOff);
      }
      // Volta o botão para false para funcionar como um botão de pulso (trigger)
      param->updateAndReport(value(false));
    }
  }
}

// ---------------- VERIFICAR BOTÕES FÍSICOS ----------------
void verificarBotao(Botao &btn) {
  bool leituraAtual = digitalRead(btn.pino);

  if (leituraAtual != btn.ultimaLeitura) {
    btn.ultimoTempo = millis();
  }

  if ((millis() - btn.ultimoTempo) > TEMPO_DEBOUNCE) {
    if (leituraAtual != btn.estadoEstavel) {
      btn.estadoEstavel = leituraAtual;
      if (btn.estadoEstavel == LOW) {
        Serial.print("Botao fisico pressionado: ");
        Serial.println(btn.nome);
        transmitirSinal(btn.nome, btn.sinal, btn.tamanho);
      }
    }
  }

  btn.ultimaLeitura = leituraAtual;
}

// ---------------- LER E ENVIAR TEMPERATURA DHT11 ----------------
void lerEEnviarTemperatura() {
  if (millis() - ultimaLeituraDHT >= INTERVALO_DHT_MS) {
    ultimaLeituraDHT = millis();

    float temp = dht.readTemperature();
    if (isnan(temp)) {
      Serial.println("Falha ao ler o sensor DHT11 no IO15!");
      return;
    }

    Serial.printf("Temperatura DHT11: %.1f C\n", temp);
    if (sensor_temp) {
      sensor_temp->updateAndReportParam("Temperature", temp);
    }
  }
}

// ---------------- SETUP ----------------
void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(gpio_0, INPUT_PULLUP);
  for (uint8_t i = 0; i < TOTAL_BOTOES; i++) {
    pinMode(botoes[i].pino, INPUT_PULLUP);
  }

  emissor.begin();
  dht.begin();

  Node my_node = RMaker.initNode("Ar-Condicionado LAB01");

  // Cria os 2 botões no RainMaker (ON e OFF)
  switch_on  = new Switch("Ligar Ar (ON)", NULL);
  switch_off = new Switch("Desligar Ar (OFF)", NULL);
  // Cria o sensor de temperatura no RainMaker
  sensor_temp = new TemperatureSensor("Temperatura Sala");

  if (!switch_on || !switch_off || !sensor_temp) {
    Serial.println("Erro ao criar dispositivos no RainMaker!");
    return;
  }

  switch_on->addCb(write_callback);
  switch_off->addCb(write_callback);

  // Define estado inicial desligado para os botões de pulso
  switch_on->updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, false);
  switch_off->updateAndReportParam(ESP_RMAKER_DEF_POWER_NAME, false);

  my_node.addDevice(*switch_on);
  my_node.addDevice(*switch_off);
  my_node.addDevice(*sensor_temp);

 //RMaker.enableOTA(OTA_USING_TOPICS);
  RMaker.enableTZService();
  //RMaker.enableSchedule();
  //RMaker.enableScenes();
  //initAppInsights();
  RMaker.enableSystemService(SYSTEM_SERV_FLAGS_ALL, 2, 2, 2);

  RMaker.start();

  WiFi.onEvent(sysProvEvent);
#if CONFIG_IDF_TARGET_ESP32S2
  WiFiProv.beginProvision(WIFI_PROV_SCHEME_SOFTAP, WIFI_PROV_SCHEME_HANDLER_NONE,
                          WIFI_PROV_SECURITY_1, pop, service_name);
#else
  WiFiProv.beginProvision(WIFI_PROV_SCHEME_BLE, WIFI_PROV_SCHEME_HANDLER_FREE_BTDM,
                          WIFI_PROV_SECURITY_1, pop, service_name);
#endif

  Serial.println("Sistema RainMaker + IR + DHT11 iniciado!");
}

// ---------------- LOOP ----------------
void loop() {
  // Verifica botões físicos ON e OFF
  for (uint8_t i = 0; i < TOTAL_BOTOES; i++) {
    verificarBotao(botoes[i]);
  }

  // Lê DHT11 e envia para o RainMaker
  lerEEnviarTemperatura();

  // Botão BOOT (GPIO 0) para resetar Wi-Fi ou fábrica
  if (digitalRead(gpio_0) == LOW) {
    delay(100);
    unsigned long startTime = millis();
    while (digitalRead(gpio_0) == LOW) {
      delay(50);
    }
    unsigned long duration = millis() - startTime;

    if (duration > 10000) {
      Serial.println("Reset de fabrica...");
      RMakerFactoryReset(2);
    } else if (duration > 3000) {
      Serial.println("Reset de Wi-Fi...");
      RMakerWiFiReset(2);
    }
  }
}
