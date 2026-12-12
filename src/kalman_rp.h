#pragma once
#include <math.h>

// EKF: x=[roll,pitch,bias_p,bias_q], rad y rad/s; yaw no observable.
// El sesgo r se calibra al inicio, no se estima aqui. ZYX, FRD.
struct KalmanRP {
  float x[4]={}, P[4][4]={};
  float sigmaGyro=0.02f, sigmaBias=0.001f;
  float R0[2]={0.0012f,0.0012f}, Rscale=1;
  float innov[2]={};
  bool inicializado=false;
  static float wrap(float a){return atan2f(sinf(a),cosf(a));}
  void reset(float roll,float pitch,float rRoll,float rPitch,float sg){
    for(int i=0;i<4;i++) {x[i]=0; for(int j=0;j<4;j++)P[i][j]=0;}
    x[0]=roll; x[1]=pitch;
    R0[0]=fmaxf(rRoll,0.00121847f); R0[1]=fmaxf(rPitch,0.00121847f); // 2 deg rms minimo
    sigmaGyro=fmaxf(sg,0.02f);
    P[0][0]=P[1][1]=0.000304617f; // 1 deg rms
    P[2][2]=P[3][3]=0.000304617f; // 1 deg/s rms
    innov[0]=innov[1]=0; Rscale=1; inicializado=true;
  }
  bool predict(const float g[3],float dt){
    if(!inicializado || !(dt>0 && dt<=0.05f))return false;
    float f=x[0],t=x[1],s=sinf(f),c=cosf(f),ct=cosf(t);
    if(fabsf(ct)<0.35f)return false;
    float tt=tanf(t),p=g[0]-x[2],q=g[1]-x[3],r=g[2];
    float A[4][4]={{1+dt*(c*q-s*r)*tt,dt*(s*q+c*r)/(ct*ct),-dt,-dt*s*tt},
                   {dt*(-s*q-c*r),1,0,-dt*c},{0,0,1,0},{0,0,0,1}};
    float G[2][3]={{1,s*tt,c*tt},{0,c,-s}};
    float AP[4][4]={},N[4][4]={};
    for(int i=0;i<4;i++)for(int j=0;j<4;j++)for(int k=0;k<4;k++)AP[i][j]+=A[i][k]*P[k][j];
    for(int i=0;i<4;i++)for(int j=0;j<4;j++)for(int k=0;k<4;k++)N[i][j]+=AP[i][k]*A[j][k];
    for(int i=0;i<2;i++)for(int j=0;j<2;j++)for(int k=0;k<3;k++)N[i][j]+=G[i][k]*G[j][k]*sigmaGyro*sigmaGyro*dt*dt;
    for(int i=2;i<4;i++)N[i][i]+=sigmaBias*sigmaBias*dt;
    for(int i=0;i<4;i++)for(int j=0;j<4;j++)P[i][j]=N[i][j];
    x[0]=wrap(f+dt*(p+(s*q+c*r)*tt)); x[1]=t+dt*(c*q-s*r);
    return valido();
  }
  // Actualizacion escalar secuencial: H selecciona el angulo. Joseph evita
  // perdida de simetria/positividad de P por cancelacion numerica.
  void updateAxis(int a,float y,float R){
    float nu=wrap(y-x[a]); innov[a]=nu;
    float S=P[a][a]+R;
    if(!isfinite(S)||S<=0.0f)return;
    // Huber: una innovacion grande reduce su influencia, no apaga motores.
    float nis=nu*nu/S;
    if(nis>9.0f)R*=fminf(100.0f,nis/9.0f);
    S=P[a][a]+R;
    float K[4],B[4][4],BP[4][4]={},N[4][4]={};
    for(int i=0;i<4;i++)K[i]=P[i][a]/S;
    for(int i=0;i<4;i++)for(int j=0;j<4;j++)B[i][j]=(i==j?1.0f:0.0f)-(j==a?K[i]:0.0f);
    for(int i=0;i<4;i++)for(int j=0;j<4;j++)for(int k=0;k<4;k++)BP[i][j]+=B[i][k]*P[k][j];
    for(int i=0;i<4;i++)for(int j=0;j<4;j++){
      for(int k=0;k<4;k++)N[i][j]+=BP[i][k]*B[j][k];
      N[i][j]+=K[i]*R*K[j];
    }
    for(int i=0;i<4;i++){x[i]+=K[i]*nu;for(int j=0;j<4;j++)P[i][j]=0.5f*(N[i][j]+N[j][i]);}
    x[0]=wrap(x[0]);
  }
  bool correct(float roll,float pitch,float norm,float norm0){
    if(!isfinite(norm)||!isfinite(roll)||!isfinite(pitch))return false;
    float dev=fabsf(norm-norm0);
    Rscale=1.0f+fminf(999.0f,(dev/0.08f)*(dev/0.08f)*9.0f);
    innov[0]=wrap(roll-x[0]);innov[1]=wrap(pitch-x[1]);
    if(dev<0.35f){updateAxis(0,roll,R0[0]*Rscale);updateAxis(1,pitch,R0[1]*Rscale);}
    else Rscale=1000; // aceleracion externa: solo prediccion
    return valido();
  }
  bool valido() const {
    for(int i=0;i<4;i++){if(!isfinite(x[i])||P[i][i]<0)return false;for(int j=0;j<4;j++)if(!isfinite(P[i][j]))return false;}
    return fabsf(cosf(x[1]))>=0.35f;
  }
};
