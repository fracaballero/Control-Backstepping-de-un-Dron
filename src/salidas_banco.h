#pragma once
#include <Arduino.h>
#include <esp_arduino_version.h>
#include <math.h>

// Banco de pruebas SIN HELICES. Vista superior, +X adelante:
// M1 FD, M2 FI, M3 TI, M4 TD.
constexpr uint8_t PIN_RX[6] = {4, 5, 6, 7, 15, 16};
constexpr uint8_t PIN_ESC[4] = {10, 13, 12, 11};
constexpr uint32_t ESC_HZ = 400;           // ESCs de 400 Hz
constexpr uint8_t ESC_BITS = 14;
constexpr uint32_t ESC_CUENTAS = 1UL << ESC_BITS;
constexpr int ESC_PARO = 1000;
constexpr int ESC_TOPE_BANCO = 2000;       // limite conservador, banco SIN HELICES
constexpr uint32_t TAREA_ESC_MS = 5;
static_assert(ESC_TOPE_BANCO * ESC_HZ < 1000000UL, "Pulso excede periodo PWM");
constexpr int RX_GAS_BAJO = 1100;
constexpr int RX_GAS_MAX = 2000;           // ajustar al maximo real de CH3 medido en monitor
static_assert(RX_GAS_MAX > RX_GAS_BAJO, "Rango CH3 incorrecto");
constexpr bool USAR_CH5 = true;            // CH5 obligatorio
constexpr bool INVERTIR_CH5 = false;       // true si el canal CH5 viene invertido
constexpr uint32_t RX_CADUCA_US = 200000;      // 200 ms sin pulsos frescos
constexpr uint32_t CONTROL_CADUCA_US = 100000; // fallo persistente de control: 100 ms
// Conversion local torque -> PWM. Parametros sin identificar: NO son de vuelo.
constexpr float GANANCIA_BANCO = 1500.0f; // fallback RP [us/Nm]
constexpr float BRAZO_X_M = 0.159099f; // diagonal nominal 450 mm / (2*sqrt(2))
constexpr float PENDIENTE_EMPUJE_N_US = 0.0f; // dF/dPWM medido cerca del punto de trabajo
constexpr float COEF_REACCION_M = 0.0f; // Q/F medido [Nm/N]
constexpr bool USAR_MODELO_MEDIDO = false;
constexpr bool HABILITAR_YAW_BANCO = false;
// Signo del torque de reaccion del CUERPO para cada motor. 0 = desconocido.
// Debe identificarse, con signos alternados y opuestos iguales.
constexpr int SIGNO_YAW[4]={0,0,0,0};
static_assert(!USAR_MODELO_MEDIDO || PENDIENTE_EMPUJE_N_US>0, "Identificar pendiente de empuje");
static_assert(!HABILITAR_YAW_BANCO || (USAR_MODELO_MEDIDO && COEF_REACCION_M>0 &&
  (SIGNO_YAW[0]==1 || SIGNO_YAW[0]==-1) && SIGNO_YAW[2]==SIGNO_YAW[0] &&
  SIGNO_YAW[1]==-SIGNO_YAW[0] && SIGNO_YAW[3]==SIGNO_YAW[1]), "Identificar modelo y signos de yaw");
// Margen diferencial por motor a rampa completa, solo banco sin helices.
constexpr float LIMITE_DELTA_US = 100.0f;
static_assert(2.0f*LIMITE_DELTA_US <= ESC_TOPE_BANCO-ESC_PARO,
              "El diferencial debe caber en el rango PWM de banco");
constexpr float RAMPA_FIN_US = 1200.0f;
constexpr float SLEW_RP_US_S = 1200.0f; // limite vectorial de PWM diferencial [us/s]

inline float gananciaRP(){return USAR_MODELO_MEDIDO ? 1.0f/(4.0f*BRAZO_X_M*PENDIENTE_EMPUJE_N_US) : GANANCIA_BANCO;}
inline float gananciaYaw(){return HABILITAR_YAW_BANCO ? 1.0f/(4.0f*COEF_REACCION_M*PENDIENTE_EMPUJE_N_US) : 0.0f;}

enum ModoBanco { PARADO = 0, MANUAL = 1, BACKSTEP = 2 };
struct CanalRX {
  uint8_t pin;
  volatile uint32_t inicio = 0, ancho = 0, actualizado = 0;
  volatile bool esperandoBajada = false, recibido = false;
};
CanalRX canalesRX[6];
portMUX_TYPE cerrojoRX = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE cerrojoSalida = portMUX_INITIALIZER_UNLOCKED;
struct EstadoBanco {
  int salida[4] = {1000,1000,1000,1000};
  uint32_t rc[6] = {};
  bool rcOK = false, salud = false, armado = false;
  int modo = BACKSTEP;
  int seleccionado = 5; // 1..4 individual, 5 todos, 0 ninguno
  int base = ESC_PARO; // solicitada por CH3
  int baseAplicada = ESC_PARO;
  int tope = ESC_TOPE_BANCO;
  bool saturado = false;
  float correccion[4] = {};
  float solicitada[4] = {};
  float factorCorreccion = 0;
  int motivo = 0;
  int ultimoFallo = 0;
  uint32_t cortesControl = 0;
  uint32_t edadControlUs = 0;
  uint32_t cortesRC = 0;        // veces que se perdieron los pulsos de CH3/CH5
  uint32_t pulsosInvalidos = 0; // pulsos fuera de 900..2100 us ignorados (ruido)
};
EstadoBanco estadoBanco;
bool controlBancoValido = false;
uint32_t controlBancoActualizado = 0;
float torqueBanco[3] = {};
int solicitudBanco = -1;
float frecuenciaRealESC[4] = {};
TaskHandle_t tareaBancoHandle = nullptr;
volatile uint32_t pulsosInvalidos = 0;
uint32_t cortesRC = 0;

void ARDUINO_ISR_ATTR capturarPulso(void *argumento) {
  CanalRX *c = static_cast<CanalRX *>(argumento);
  uint32_t ahora = micros();
  bool alto = digitalRead(c->pin);
  portENTER_CRITICAL_ISR(&cerrojoRX);
  if (alto) {
    c->inicio = ahora; c->esperandoBajada = true;
  } else if (c->esperandoBajada) {
    uint32_t ancho = ahora - c->inicio;
    c->esperandoBajada = false;
    if (ancho >= 900 && ancho <= 2100) {
      c->ancho = ancho; c->actualizado = ahora; c->recibido = true;
    } else {
      // Pulso corrupto por ruido: se ignora y se conserva el ultimo valido.
      ++pulsosInvalidos;
    }
  }
  portEXIT_CRITICAL_ISR(&cerrojoRX);
}

void escribirESCBanco(uint8_t motor, int pulsoUs) {
  pulsoUs = constrain(pulsoUs, ESC_PARO, ESC_TOPE_BANCO);
  uint32_t duty = uint32_t(lroundf(pulsoUs * frecuenciaRealESC[motor] * ESC_CUENTAS / 1000000.0f));
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_ESC[motor], duty);
#else
  ledcWrite(motor, duty);
#endif
}
void apagarPWMFatal() {
  for (uint8_t i = 0; i < 4; ++i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    ledcDetach(PIN_ESC[i]);
#else
    ledcDetachPin(PIN_ESC[i]);
#endif
    pinMode(PIN_ESC[i], OUTPUT); digitalWrite(PIN_ESC[i], LOW);
  }
}
void publicarControlBanco(bool valido, const float *t = nullptr) {
  bool ok = valido && t && isfinite(t[0]) && isfinite(t[1]) && isfinite(t[2]);
  portENTER_CRITICAL(&cerrojoSalida);
  controlBancoValido = ok;
  if (ok) controlBancoActualizado = micros();
  for (int i=0; i<3; ++i) torqueBanco[i] = ok ? t[i] : 0.0f;
  portEXIT_CRITICAL(&cerrojoSalida);
}
EstadoBanco leerEstadoBanco() {
  portENTER_CRITICAL(&cerrojoSalida);
  EstadoBanco copia = estadoBanco;
  portEXIT_CRITICAL(&cerrojoSalida);
  return copia;
}

// FRD: Fz=-T. tau_x=-y*T, tau_y=x*T.
// Orden: M1 FD, M2 FI, M3 TI, M4 TD.
void distribuirCorreccionBanco(float roll, float pitch, float yaw, float salida[4]) {
  salida[0] = -roll + pitch;
  salida[1] =  roll + pitch;
  salida[2] =  roll - pitch;
  salida[3] = -roll - pitch;
  for (int i=0; i<4; ++i) salida[i] += SIGNO_YAW[i]*yaw;
}

struct SuavizadorRP {
  float previo[4]={};
  void reset(){for(int i=0;i<4;i++)previo[i]=0;}
  float actualizar(int base,const float t[3],float dt,float out[4],
                   float solicitada[4],bool &limitado){
    const float r=t[0]*gananciaRP(), p=t[1]*gananciaRP(), y=t[2]*gananciaYaw();
    distribuirCorreccionBanco(r,p,y,solicitada);

    const float rampa=constrain((base-ESC_PARO)/(RAMPA_FIN_US-ESC_PARO),0.0f,1.0f);
    const float f=rampa*rampa*(3.0f-2.0f*rampa);
    const float cap=fminf(LIMITE_DELTA_US,float(base-ESC_PARO))*f;
    const float rp=fabsf(r)+fabsf(p);
    limitado=rp>cap;
    const float sRP=limitado ? cap/rp : 1.0f;
    const float margenYaw=fmaxf(0.0f,cap-rp*sRP);
    const float yAplicado=constrain(y,-margenYaw,margenYaw);
    limitado=limitado || y!=yAplicado;

    if(base<=ESC_PARO){
      reset();
      for(int i=0;i<4;i++)out[i]=0;
      return 0;
    }

    float d[4];
    distribuirCorreccionBanco(sRP*r,sRP*p,yAplicado,d);
    float change=0;
    for(int i=0;i<4;i++)change=fmaxf(change,fabsf(d[i]-previo[i]));
    const float step=SLEW_RP_US_S*constrain(dt,0.0f,0.02f);
    const bool limitaSlew=change>step;
    const float k=limitaSlew ? step/change : 1.0f;
    float peak=0;
    for(int i=0;i<4;i++){
      previo[i]+=k*(d[i]-previo[i]);
      peak=fmaxf(peak,fabsf(previo[i]));
    }
    // Cuando baja el gas, el margen actual tiene prioridad sobre el slew.
    const bool limitaMargen=peak>cap;
    const float scale=limitaMargen ? cap/peak : 1.0f;
    limitado=limitado || limitaSlew || limitaMargen;
    for(int i=0;i<4;i++){previo[i]*=scale;out[i]=previo[i];}
    return f;
  }
};

void mezclarBanco(int base,int tope,const float d[4],int salida[4],
                  float delta[4],int &baseAplicada,bool &saturado){
  float minD=0,maxD=0;
  for(int i=0;i<4;i++){minD=fminf(minD,d[i]);maxD=fmaxf(maxD,d[i]);}
  // Desplazar colectivo si hace falta, manteniendo las diferencias entre motores.
  float span=maxD-minD;
  float scale=span>0?fminf(1.0f,float(tope-ESC_PARO)/span):1.0f;
  int lo=int(ceilf(ESC_PARO-minD*scale)),hi=int(floorf(tope-maxD*scale));
  if(lo>hi){scale=0;lo=ESC_PARO;hi=tope;}
  // delta se mide respecto del colectivo aplicado, despues de redondear.
  baseAplicada=constrain(base,lo,hi);
  saturado=saturado||scale<1.0f||baseAplicada!=base;
  for(int i=0;i<4;i++){
    salida[i]=constrain(int(lroundf(baseAplicada+d[i]*scale)),ESC_PARO,tope);
    delta[i]=salida[i]-baseAplicada;
  }
}

// Unico escritor de PWM. Sin temporizador de giro ni limite de angulo de banco.
// CH5 OFF y gas bajo habilitan un nuevo armado; un fallo persistente lo bloquea
// hasta repetir esa secuencia. M/B se seleccionan solo con CH5 OFF y gas bajo.
struct ArmadoBanco {
  bool listo = false, armado = false;
  int actualizar(bool rcOK, bool off, bool on, bool gasBajo, bool modoOK, bool ctrlOK) {
    if (!rcOK || !modoOK || !ctrlOK) {
      listo = false; armado = false;
      return !rcOK ? 2 : (!modoOK ? 4 : 3);
    }
    if (off) { armado = false; listo = gasBajo; return 5; }
    if (!on) { armado = false; listo = false; return 5; }
    if (!armado && listo && gasBajo) { armado = true; listo = false; }
    return armado ? 0 : 7;
  }
};
void tareaBanco(void *) {
  EstadoBanco e;
  TickType_t ultimaActivacion = xTaskGetTickCount();
  bool rcOKPrevio = false;
  ArmadoBanco armado;
  SuavizadorRP suavizador;
  uint32_t anteriorUs=micros();
  for (;;) {
    uint32_t tiempos[6]; bool recibidos[6];
    portENTER_CRITICAL(&cerrojoRX);
    for (int i=0; i<6; ++i) {
      e.rc[i]=canalesRX[i].ancho; tiempos[i]=canalesRX[i].actualizado;
      recibidos[i]=canalesRX[i].recibido;
    }
    e.pulsosInvalidos = pulsosInvalidos;
    portEXIT_CRITICAL(&cerrojoRX);
    uint32_t ahoraUs=micros();
    float dtRP=uint32_t(ahoraUs-anteriorUs)*1e-6f; anteriorUs=ahoraUs;
    e.rcOK = recibidos[2] &&
      uint32_t(ahoraUs-tiempos[2])<=RX_CADUCA_US &&
      (!USAR_CH5 || (recibidos[4] && uint32_t(ahoraUs-tiempos[4])<=RX_CADUCA_US));
    if (e.rcOK) rcOKPrevio = true;
    else if (rcOKPrevio) { rcOKPrevio = false; ++cortesRC; }
    e.cortesRC = cortesRC;
    bool apagado=e.rcOK && (INVERTIR_CH5 ? e.rc[4]>1700 : e.rc[4]<1300);
    bool encendido=e.rcOK && (INVERTIR_CH5 ? e.rc[4]<1300 : e.rc[4]>1700);
    bool gasBajo=e.rcOK && e.rc[2]<=RX_GAS_BAJO;
    bool valido; uint32_t actualizado; int pedido; float t[3];
    portENTER_CRITICAL(&cerrojoSalida);
    valido=controlBancoValido; actualizado=controlBancoActualizado;
    for(int i=0;i<3;++i) t[i]=torqueBanco[i];
    pedido=solicitudBanco; solicitudBanco=-1;
    portEXIT_CRITICAL(&cerrojoSalida);
    // micros() DESPUES de la copia atomica: evita edad negativa por concurrencia.
    e.edadControlUs=uint32_t(micros()-actualizado);
    e.salud=valido && e.edadControlUs<=CONTROL_CADUCA_US;
    if (pedido==0) { e.modo=PARADO; e.seleccionado=0; }
    else if (pedido>=1 && pedido<=6 && apagado && gasBajo) {
      e.modo=pedido==6 ? BACKSTEP : MANUAL;
      e.seleccionado=pedido==6 ? 5 : pedido;
    }
    bool estabaArmado=armado.armado;
    e.motivo=armado.actualizar(e.rcOK,apagado,encendido,gasBajo,
                               e.modo!=PARADO,e.modo!=BACKSTEP || e.salud);
    e.armado=armado.armado;
    if (estabaArmado && (e.motivo==2 || e.motivo==3 || e.motivo==4)) {
      e.ultimoFallo=e.motivo;
      if (e.motivo==3) ++e.cortesControl;
    }
    e.tope=ESC_TOPE_BANCO;
    e.base=ESC_PARO; e.baseAplicada=ESC_PARO; e.saturado=false;
    for(int i=0;i<4;++i) { e.salida[i]=ESC_PARO; e.correccion[i]=0; e.solicitada[i]=0; }
    e.factorCorreccion=0;
    if (!e.armado || e.modo!=BACKSTEP) suavizador.reset();
    if (e.armado) {
      int gas=constrain(int(e.rc[2]),RX_GAS_BAJO,RX_GAS_MAX);
      e.base=map(gas,RX_GAS_BAJO,RX_GAS_MAX,ESC_PARO,e.tope);
      e.baseAplicada=e.base;
      if (e.modo==BACKSTEP) {
        float suave[4];
        e.factorCorreccion=suavizador.actualizar(e.base,t,dtRP,suave,e.solicitada,e.saturado);
        mezclarBanco(e.base,e.tope,suave,e.salida,e.correccion,e.baseAplicada,e.saturado);
      }
      else for(int i=0;i<4;++i) if(e.seleccionado==5 || e.seleccionado==i+1) e.salida[i]=e.base;
    }
    for (int i=0;i<4;++i) escribirESCBanco(i,e.salida[i]);
    portENTER_CRITICAL(&cerrojoSalida); estadoBanco=e; portEXIT_CRITICAL(&cerrojoSalida);
    vTaskDelayUntil(&ultimaActivacion, pdMS_TO_TICKS(TAREA_ESC_MS) ? pdMS_TO_TICKS(TAREA_ESC_MS) : 1);
  }
}

bool iniciarBanco() {
  for(uint8_t i=0;i<4;++i) { pinMode(PIN_ESC[i],OUTPUT); digitalWrite(PIN_ESC[i],LOW); }
  for(uint8_t i=0;i<4;++i) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
    if(!ledcAttach(PIN_ESC[i],ESC_HZ,ESC_BITS)) { apagarPWMFatal(); return false; }
    frecuenciaRealESC[i]=ledcReadFreq(PIN_ESC[i]);
#else
    frecuenciaRealESC[i]=ledcSetup(i,ESC_HZ,ESC_BITS);
    if(frecuenciaRealESC[i]<=0) { apagarPWMFatal(); return false; }
    ledcAttachPin(PIN_ESC[i],i);
#endif
    if(fabsf(frecuenciaRealESC[i]-ESC_HZ)>1.0f) { apagarPWMFatal(); return false; }
    escribirESCBanco(i,ESC_PARO);
  }
  for(uint8_t i=0;i<6;++i) {
    canalesRX[i].pin=PIN_RX[i]; pinMode(PIN_RX[i],INPUT_PULLDOWN);
    attachInterruptArg(PIN_RX[i],capturarPulso,&canalesRX[i],CHANGE);
  }
  if(xTaskCreatePinnedToCore(tareaBanco,"ESC_banco",4096,nullptr,3,&tareaBancoHandle,0)!=pdPASS) {
    apagarPWMFatal(); return false;
  }
  return true;
}
void atenderConsolaBanco() {
  for(int n=0;n<16 && Serial.available();++n) {
    char c=Serial.read(); int pedido=-1;
    if(c>='0' && c<='5') pedido=c-'0';
    else if(c=='X'||c=='x') pedido=0;
    else if(c=='M'||c=='m') pedido=5;
    else if(c=='B'||c=='b') pedido=6;
    if(pedido<0) continue;
    portENTER_CRITICAL(&cerrojoSalida);
    if(solicitudBanco!=0 || pedido==0) solicitudBanco=pedido;
    portEXIT_CRITICAL(&cerrojoSalida);
    Serial.printf("# Solicitud %c (M/B solo CH5 OFF y gas bajo).\n",c);
  }
}
void informarBanco() {
  EstadoBanco e=leerEstadoBanco();
  const char *modo=e.modo==BACKSTEP?"BACKSTEPPING_RP":(e.modo==MANUAL?"MANUAL":"PARADO");
  Serial.printf("# BANCO modo=%s CH3=%lu CH5=%lu RC=%d IMU_CTRL=%d seleccionado=%d armado=%d motivo=%d tope=%d base=%d aplicada=%d saturado=%d ESC=%d,%d,%d,%d us cortesRC=%lu pulsosInvalidos=%lu fallo=%d cortesIMU=%lu edadCtrl_us=%lu\n",
    modo,(unsigned long)e.rc[2],(unsigned long)e.rc[4],e.rcOK,e.salud,e.seleccionado,e.armado,e.motivo,e.tope,e.base,e.baseAplicada,e.saturado,e.salida[0],e.salida[1],e.salida[2],e.salida[3],
    (unsigned long)e.cortesRC,(unsigned long)e.pulsosInvalidos,e.ultimoFallo,
    (unsigned long)e.cortesControl,(unsigned long)e.edadControlUs);
}
