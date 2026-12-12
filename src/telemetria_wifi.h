#pragma once
#include <WiFi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <lwip/sockets.h>
#include <lwip/inet.h>
#include <cstring>

// AP local. Solo emite UDP; no recibe comandos ni modifica el control.
constexpr char WIFI_SSID[]="F450-BANCO";
constexpr char WIFI_PASS[]="F450banco2026";
constexpr uint16_t WIFI_PORT=4210;
struct PaqueteWifi { char data[800]; uint16_t n; };
static QueueHandle_t colaWifi=nullptr;
static void tareaWifi(void*) {
  int fd=socket(AF_INET,SOCK_DGRAM,IPPROTO_UDP);
  if(fd>=0){
    int yes=1;
    setsockopt(fd,SOL_SOCKET,SO_BROADCAST,&yes,sizeof(yes));
  }
  sockaddr_in destino{};
  destino.sin_family=AF_INET;destino.sin_port=htons(WIFI_PORT);
  destino.sin_addr.s_addr=inet_addr("192.168.4.255");
  PaqueteWifi p{};
  for(;;){
    if(xQueueReceive(colaWifi,&p,portMAX_DELAY)==pdTRUE && fd>=0){
      // Si la red no puede transmitir, se descarta el paquete; no se bloquea el control.
      sendto(fd,p.data,p.n,MSG_DONTWAIT,(sockaddr*)&destino,sizeof(destino));
    }
  }
}
static void iniciarWifi(){
  WiFi.mode(WIFI_AP);
  if(!WiFi.softAPConfig(IPAddress(192,168,4,1),IPAddress(192,168,4,1),IPAddress(255,255,255,0)) || !WiFi.softAP(WIFI_SSID,WIFI_PASS)){
    Serial.println("# WIFI no disponible; control independiente del WiFi");return;
  }
  colaWifi=xQueueCreate(1,sizeof(PaqueteWifi));
  if(!colaWifi){Serial.println("# WIFI sin memoria para cola");return;}
  if(xTaskCreatePinnedToCore(tareaWifi,"telemetria",4096,nullptr,1,nullptr,0)!=pdPASS){
    vQueueDelete(colaWifi);colaWifi=nullptr;Serial.println("# WIFI tarea no iniciada");return;
  }
  Serial.println("# WIFI F450-BANCO IP 192.168.4.1 UDP 4210 (solo lectura)");
}
static void publicarWifi(const char* csv,int n){
  if(!colaWifi || n<=0 || n>780)return;
  PaqueteWifi p{};
  const char prefijo[]="F450V5,";
  memcpy(p.data,prefijo,sizeof(prefijo)-1);
  memcpy(p.data+sizeof(prefijo)-1,csv,n);
  p.n=n+sizeof(prefijo)-1;
  xQueueOverwrite(colaWifi,&p);
}
