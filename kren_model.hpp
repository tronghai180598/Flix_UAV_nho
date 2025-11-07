#ifndef __KrenMdl_HPP
#define __KrenMdl_HPP

void integr(float dt, float inp, float tm, float& out);
void intert(float dt, float inp, float k, float tm, float& out);
void rldiff(float dt, float dinp, float tdf, float tm, float& out);
void saturate(float& val, float min, float max);
float my_rand(float min, float max);


class KrenMdl {
  float mTms = 0;
  char msg[32];
protected:
public:
  float nFi=0;
  float nVi=0;
  float nsFi=0;
  float nsVi=0;
  float mTf;  /// Время интергирования от скорости до значения угла гиросокпа, и определяется его параметрами 
  float mTv;  /// Вhемя интергирования от приложеной силы на скорость, зависит от массы коптера и мощности двигателя
  float mTm;  /// время инерции двигателя и ESC проеобразователя частоты
  float mFi=0;  /// значение угла гиросокпа +-180 ` или -+ 3.141592654 Rad Tf = 1/34.907 = 0.02864789 s
  float mVi=0;  /// скорость изменения угла гиросокпа в диапазоне +-2000  `/s ( или можно 34.907  Rad/s 34907  mRad/s)
  float mAc=0;  /// ускорение, которое пропорционально силе тяги
  float mPreAc=0;  /// ускорение, которое пропорционально силе тяги
  float mOfsVi = 0;
  float mOfsUm = 0;

  KrenMdl(float Tf, float Tv, float Tm);
  KrenMdl();
  
  void setParam (float Tf, float Tv, float Tm);
  float getFi();
  float getVi();
  float getTr();
  float updateMdl(float inp, float dt, float ul);
  float updateMdl(float inp, float dt);
  char* print();
};

#endif /* __KrenMdl_HPP */