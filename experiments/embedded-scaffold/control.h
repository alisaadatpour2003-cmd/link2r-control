/*
 * control.h
 *
 *  Created on: Nov 6, 2025
 *      Author: Aryan
 */

#ifndef CONTROL_H_
#define CONTROL_H_



inline Vector3i Modulate(const Vector2f& Vin, const float& Vdc,const float& ARR) {
    Vector3f vmod = xy2abcMat * Vin;
    float v0 = 0.5f * (vmod.maxCoeff() + vmod.minCoeff());
    vmod.array() -= v0;
    vmod.array() *= 1.0f / Vdc;
    vmod.array() += 0.5f;
    vmod.array() *= ARR;
    vmod = vmod.cwiseMax(ARR * 0.02f).cwiseMin(ARR * 0.97f);
    return vmod.cast<int>();
}

struct LowPass {
    float y = 0.0f;
    float alpha = 0.0f;

    void init(float cutoff, float Ts) {
        alpha = 1.0f - expf(-2.0f * _pi * cutoff * Ts);
    }

    void reset(float val = 0.0f) {
        y = val;
    }

    float update(float& x) {
        y += alpha * (x - y);
        return y;
    }
};

struct PID {
    float Kp = 0.0f;
    float Ki = 0.0f;
    float Kd = 0.0f;
    float Ts = 0.0f;
    float Fs = 0.0f;
    float Kf = 0.0f;
    float K_dif;
    float K_int;
    float outMax = 0.0f;
    float outMin = 0.0f;
    float out;

    float integral = 0.0f;
    float err_lpf = 0.0f;
    float derivative = 0.0f;

    inline PID(float Kp_, float Ki_, float Kd_, float Kf_, float Ts_, float outMax_, float outMin_) :
        Kp(Kp_), Ki(Ki_), Kd(Kd_), Kf(Kf_), Ts(Ts_), outMax(outMax), outMin(outMin)
    {
        init();
    }

    inline void init() {
        Fs = 1.0f / Ts;
        K_dif = Fs * Kd * (Kf / (1.0f - Kf));
        K_int = Ki * Ts;
    }

    inline void reset(float integ0 = 0.0f, float err0 = 0.0f) {
        integral = integ0;
        err_lpf = err0;
    }

    inline float update(float err) {
        integral += K_int * err;
        err_lpf += Kf * (err - err_lpf);
        derivative = K_dif * (err - err_lpf);
        out = Kp * err + integral + derivative;
        if (out > outMax) {
            out = outMax;
            if (err > 0.0f) {
                integral -= K_int * err;
            }
        }
        if (out < outMin) {
            out = outMin;
            if (err < 0.0f) {
                integral -= K_int * err;
            }
        }
        return out;
    }
};

struct CurrentController {

    //State
    Vector2f integral = Vector2f::Zero();

    //Signal
    Vector2f Vout;

    //parameter
    float Kp = 0.0f;
    float Ki = 0.0f;
    float Ts = 0.0f;

    //Internal Parameter
    float K_int = 0.0f;

    inline void init() {
        K_int = Ki * Ts;
    }
    inline void reset(Vector2f intVal = Vector2f::Zero()) {
        integral = intVal;
    }
    inline Vector2f update(const Vector2f& err, const float& Vmax) {
        float intAmp1 = integral.norm();
        integral += err * K_int;
        float intAmp2 = integral.norm();
        if (intAmp2 > Vmax * 2.0f) {
            integral *= (Vmax / intAmp2);
            intAmp2 = Vmax;
        }
        Vout = err * Kp + integral;
        float Vamp = Vout.norm();
        if (Vamp > Vmax) {
            Vout *= (Vmax / Vamp);
            integral *= (std::fmin(intAmp1, intAmp2) / intAmp2);
        }
        return Vout;
    }
};

struct SineGen {
    float amp = 0.0f;
    float frq = 0.0f;
    float theta = 0.0f;
    float Ts = 0.0f;
    Vector2f Vout;

    inline SineGen(float amp_, float frq_, float theta_, float Ts_)
        : amp(amp_), frq(frq_), theta(theta_), Ts(Ts_), Vout(Vector2f::Zero()) {}

    inline void reset(const float& theta_) {
        theta = theta_;
    }

    inline Vector2f update(void) {
        theta += frq * Ts;
        theta = wrap2pifst(theta);
        float c, s;
        cost_sint(theta, c, s);
        Vout.x() = amp * c;
        Vout.y() = amp * s;
        return Vout;
    }
};

struct PeriodicAverage {
    float sum=0.0f, c=0.0f, avg=0.0f;
    int length=0, cnt=0;
    bool state=false;

    inline PeriodicAverage(int len)
        : sum(0.0f), c(0.0f), avg(0.0f), length(len), cnt(0), state(false) {}

    inline void reset() {
        sum = 0.0f;
        c = 0.0f;
        avg = 0.0f;
        cnt = 0;
        state = false;
    }

    inline bool update(float input) {
        float y = input - c;
        float t = sum + y;
        c = (t - sum) - y;
        sum = t;
        cnt++;
        if (cnt >= length) {
            avg = sum / length;
            sum = 0.0f;
            c = 0.0f;
            cnt = 0;
            state = true; // period done
        }
        state = false;
        return state;
    }
};

struct Measurement {
    int &Ia,&Ic,&Vdc;
    inline Measurement(int &Ia_, int &Ic_, int &Vdc_)
        : Ia(Ia_), Ib(Ic_), Vdc(Vdc_) {}
    Vector2f Vxy = Vector2f::Zero();
    Vector2f Vdq = Vector2f::Zero();
    Vector2f Ixy = Vector2f::Zero();
    Vector2f Idq = Vector2f::Zero();
    Vector3f Vabc = Vector3f::Zero();
    Vector3f Iabc = Vector3f::Zero();
    float thetaDq = 0.0f;
    float Vdc = 0.0f;

    float Ia0=0.0f,Ic0=0.0f;
    float currentGain=0.0f;
    float voltageGain=0.0f;
    float vdc0=0.0f, vdcGain=0.0f;

    PeriodicAverage avgA(10000),avgC(10000);

    inline void calibrate() {
        if (vdc<9.0f){
            avgA.reset();
            avgC.reset();
        }else{
            if (avgA.update((float)Ia)&&avgC.update((float)Ic)){
                Ia0=avgA.avg;
                Ic0=avgC.avg;
            }
        }

    }
    inline void Convert() {
        vdc = (((float)Vdc)-vdc0)*vdcGain;
        Iabc.x()=((float)Ia)-Ia0;
        Iabc.z()=((float)Ic)-Ic0;
        Iabc.y()=-Iabc.z()-Iabc.z();
        Iabc*=currentGain;
    }
};

struct PMSMModel {

    // State
    Vector2f Idq = Vector2f::Zero();
    float pos = 0.0f, spd = 0.0f;

    //signal
    Vector2f Ixy, Vdq;
    float trq;

    //Parameter
    float R, Ld, Lq, P; // resistance, inductance, flux
    float F, J;// friction, inertia
    float Ts;

    //Internal Parameter
    Matrix2f A, B, Ad, Bd;

    inline void init() {
        A <<
            -R / Ld, spd* Ld / Lq,
            -spd * Ld / Lq, -R / Lq;
        B <<
            1.0f / Ld, 0.0f,
            0.0f, 1.0f / Lq;
        c2d44(A, B, Ad, Bd, Ts);
    }
    inline void reset(Vector2f Ixy_ = Vector2f::Zero(),
        float pos_ = 0.0f,
        float spd_ = 0.0f)
    {
        Idq = Ixy_;
        pos = pos_;
        spd = spd_;
        Ixy = rotate2D(Idq, pos);
        trq = 1.5f * (P + (Ld - Lq) * Idq.x()) * Idq.y();
    }
    inline void update(const Vector2f& Vxy, const float& trqLoad) {
        A <<
            -R / Ld, spd* Ld / Lq,
            -spd * Ld / Lq, -R / Lq;
        c2d44(A, B, Ad, Bd, Ts);
        Vdq = rotate2D(Vxy, -pos);
        Idq = Ad * Idq + Bd * Vdq;
        trq = 3 / 2 * (P + (Ld - Lq) * Idq.x()) * Idq.y();
        spd = spd + (trq - spd * F - trqLoad) * Ts / J;
        pos = pos + spd * Ts;
        Ixy = rotate2D(Idq, pos);
    }
};

struct System {
    Analog asig;
    CurrentController cctrl;
    PMSMModel motor;

    Vector2f Iref;

    inline void init() {
        motor.R = 0.1f;
        motor.Ld = motor.Lq = 100e-6f;
        motor.P = 0.0044f;
        motor.Ts = 50e-6f;
        motor.F = 0.001f;
        motor.J = 0.00001f;
        motor.init();

        cctrl.Kp = 1.0f;
        cctrl.Ki = 1000.0f;
        cctrl.Ts = 50e-6f;
        cctrl.init();
    }

    inline void reset() {
        motor.reset();
        cctrl.reset();
    }

    inline void update() {
        asig.Idq = rotate2D(motor.Ixy, -motor.pos);
        Iref << 0.0f, 5.0f;
        asig.Vdq = cctrl.update(Iref - asig.Idq, 12.0f);
        asig.Vxy = rotate2D(asig.Vdq, motor.pos);
        motor.update(asig.Vxy, 0.0f);
    }
};


#endif /* CONTROL_H_ */
