#include "kren_ctrl.hpp"
#include <math.h>
#include <cstdio>

// Внешний dt из прошивки (как у вас)
extern float dt;

KrenCtrl::KrenCtrl(float Tf, float Tv, float Tm, float Tmi) {
  setParam(Tf, Tv, Tm);
  setCtrlParam();
}

KrenCtrl::KrenCtrl() {
  // defaults унаследованы из KrenMdl
  setCtrlParam();
}
void KrenCtrl::reset() {
  Ui = Uv = Um = Umm = 0.0f;
  lTr = erVi1 = 0.0f;
  mFi = mVi = 0.0f;
  oUi = 0.0f;
}
void KrenCtrl::setCtrlParam() {
  mTi = mTe = 0.1;
  float g = 2.0;
  float gk = 3;
  //mTmm = 0.05; mTv *= 1.0; mTm = 0;
  mTmm = 0;
  mTmu = mTm; //sqrt(mTm*mTm + mTmm*mTmm);
  Kpv = mTe*mTv/(55.0*mTmu*mTmu);
  Kdv = 12*mTmu*Kpv;
  Kpf = mTf / (gk * 4 * mTmu);
}

//#define stabkalm 1
//#define stabkalm 0.5
#define stabkalm 0.03
//#define stabkalm 0.01
//#define __Kalman
#ifdef  __Kalman
  #define __KlFmn 0.0042
  #define __KlFmx 0.52
  #define __KlVmn 0.042
  #define __KlVmx 0.52
#else
  #define __KlFmn stabkalm
  #define __KlFmx stabkalm
  #define __KlVmn stabkalm
  #define __KlVmx stabkalm
#endif // 

float lineTrans(float x, float x1, float x2, float y1, float y2){
  return y1 + (x - x1) * (y2 - y1) / (x2 - x1);
}

void KrenCtrl::UdateKalman(float Fi, float Vi){
  const float alphaFi = 0.1f;  // 0..1, 1 = không lọc
  const float alphaVi = 0.1f;

  mFi += (Fi - mFi) * alphaFi;
  mVi += (Vi - mVi) * alphaVi;
}
float KrenCtrl::updateCtrl(float dt, float setFi, float Fi, float Vi){

  UdateKalman(Fi, Vi);
  float Tddmpf = 10;
  rldiff(dt, Vi-mVold, Tddmpf, Tddmpf, mVid );
  mVold = Vi;
  // Закон управления — без изменений вашей логики
  erFi = setFi - mFi;
  erVi = erFi * Kpf - mVi;
  rldiff(dt, erVi - erVi1, 1.0, mTmu, lTr); erVi1 = erVi;
  Us =  erVi * Kpv + lTr * Kdv;
  Us -= Uv;
  saturate(Us, -200,200);
  integr(dt, Us, mTe, Uv); // Uv/Us = 1/(1 + s mTe)
  integr(dt, Uv, mTi, Ui);
  Um = Ui + Uv; // Um/Uv = 1 + 1/(s mTi) = (1 + s mTi)/( s mTi)
  saturate(Um, -200,200); // Um/Us = (1 + s mTi) / ( (1 + s mTe) s mTi); if mTi = mTe then Um/Us = 1 / (s mTe)
  intert(dt, Um,1.0,mTmm,Umm);
  updateMdl(dt, Ui);
  return Umm;
  }

float KrenCtrl::GetUi(){ return Um; }
