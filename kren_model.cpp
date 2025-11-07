#include "kren_model.hpp"
#include <math.h>
#include <stdlib.h>

void integr(float dt, float inp, float tm, float& out){  if(tm > dt) out += inp * dt / tm; };

void intert(float dt, float inp, float k, float tm, float& out){  
  if(tm > dt) out += (inp * k - out) * dt / tm; 
  else out = inp * k; 
};

void rldiff(float dt, float dinp, float tdf, float tm, float& out){ if(tm > dt) out += dinp * tdf/tm - out * dt / tm; };

void saturate(float& val, float min, float max){  val = (val < min)?min:(val>max?max:val); }

float my_rand(float min, float max){ return ( rand() * (max - min)) / RAND_MAX + min; }

KrenMdl::KrenMdl(float Tf, float Tv, float Tm) { mTf = Tf; mTv = Tv; mTm = Tm; mFi = 0; mVi = 0; mAc = 0; };
KrenMdl::KrenMdl() {  mTf = 1; mTv = 0.05; mTm = 0.02; mFi = 0; mVi = 0; mAc = 0;};

void KrenMdl::setParam (float Tf, float Tv, float Tm) { mTf = Tf; mTv = Tv; mTm = Tm;}

float KrenMdl::updateMdl(float dt, float inp){
  intert(dt, inp, 1.0f, mTm, mAc);
  integr(dt, mAc, mTv, mVi);  saturate(mVi, -32767.0f, 32767.0f);
  integr(dt, mVi, mTf, mFi);    saturate(mFi, -3142,3142); // pi*1000
  return mFi;
}

float KrenMdl::getFi(){ return mFi; }
float KrenMdl::getVi(){ return mVi; }
float KrenMdl::getTr(){ return mAc; }
