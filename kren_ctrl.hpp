#ifndef __KrenCtrl_HPP
#define __KrenCtrl_HPP

#include "kren_model.hpp"
extern float uc;

class KrenCtrl : public KrenMdl {
public:
  float loldVi=0, Us=0, Ui=0, lTr=0, Uv=0, Um=0, Umm=0, erVi1= 0, oUi = 0; // Uv=0, 
  float Kpf, /// коэффициент в контуре управления углом
        Kdf, /// коэффициент дифференцирования в контуре управления углом
        Kpv, /// коэффициент в контуре управления скоростью изменения угла
        Kdv, /// коэффициент дифференцирования в контуре управления скоростью изменения угла
        mTmu,/// время инерции контура по модульному оптимуму
        mTe, /// время интергратора  ограничивающего скорость изменения управляющего сигнала ESC
        mTi, /// Время интегрирования контура по углу
        //mTvr,/// оценка времени интегрированя объекта контура по скорости изменения угла mTvr = mTv при настроенной системе
        //mTmr;/// оценка времени инерции двигателя и проеобразователя частоты mTmr = mTm при настроенной системе
        mTmm;/// время дополнительной инерции
  int CtrlType  = 0;// _slCtrl_manual;
  void UdateKalman(float Fi, float Vi);
  void setCtrlParam();
  KrenCtrl(float Tf, float Tv, float Tm, float Tmi);
  KrenCtrl();
  void reset(); 
  float updateCtrl(float dt, float setFi, float Fi, float Vi);
  float GetUi();
  float mVid = 0;
  float mVold = 0;
  float muMd = 0;
  float uMold = 0;
  
  // inline void setTf_dyn(float Tf){ mTf = Tf; setCtrlParam(); }
  // inline void setTv_dyn(float Tv){ mTv = Tv; setCtrlParam(); }
  // inline void setTm_dyn(float Tm){ mTm = Tm; setCtrlParam(); }

  // inline void setKpf_dyn(float Kf){ Kpf = Kf; setCtrlParam(); }
  // inline void setKpv_dyn(float Kp){ Kpv = Kp; setCtrlParam(); }
  // inline void setKdv_dyn(float Kd){ Kdv = Kd; setCtrlParam(); }
  // inline void recomputeGains(){ setCtrlParam(); }
  float getErFi() const { return erFi; }
  float getErVi() const { return erVi; }
private:
  // ... các biến sẵn có ...
  float erFi = 0.0f;
  float erVi = 0.0f;
};

#endif /* __KrenCtrl_HPP */