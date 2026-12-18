#include "foc.h"

void get_idq_clarke_park_transformation(const float *const angle, 
                                        const struct motor_3phase_current_measured* const uwv_frame, 
                                        struct dq_frame_parameters* const dq_frame)
{
    dq_frame->id = uwv_frame->iu*hw_accel_cos(angle) + ((uwv_frame->iu + 2*uwv_frame->iv)/(SQRT_3_LOOKUP_VAL))*(hw_accel_sin(angle)); 
    dq_frame->iq = (-1)*uwv_frame->iu*hw_accel_sin(angle) + ((uwv_frame->iu + 2*uwv_frame->iv)/SQRT_3_LOOKUP_VAL)*(hw_accel_cos(angle));
}


void get_valpha_vbeta_inverse_park_transformation(const float *const angle, 
                                                  const struct dq_frame_parameters* const dq_frame, 
                                                  struct alpha_beta_frame_parameters* const alpBet_frame)
{
    alpBet_frame->valpha = dq_frame->vd*hw_accel_cos(angle) - dq_frame->vq*hw_accel_sin(angle);
    alpBet_frame->vbeta = dq_frame->vd*hw_accel_sin(angle) + dq_frame->vq*hw_accel_cos(angle);
}

int8_t get_svm_hexagon_sector_num(const struct alpha_beta_frame_parameters* const alpBet_frame)
{
    float X = SQRT_3_DIV_2_LOOKUP_VAL*alpBet_frame->valpha - 0.5f*alpBet_frame->vbeta;
    float Y = alpBet_frame->vbeta;
    float Z = 0.5f*alpBet_frame->vbeta - SQRT_3_DIV_2_LOOKUP_VAL*alpBet_frame->valpha;

    if(X >= 0 && Y >= 0 && Z < 0)
    {
        /* S1: */
        return 1;
    } else if(X >= 0 && Y >= 0 && Z >= 0)
    {
        /* S2: */
        return 2;
    } else if(X < 0 && Y >= 0 && Z >= 0)
    {
        /* S3: */
        return 3;
    } else if (X < 0 && Y < 0 && Z >= 0)
    {
        /* S4: */
        return 4;
    } else if (X < 0 && Y < 0 && Z < 0)
    {
        /* S5: */
        return 5;
    } else if (X >= 0 && Y < 0 && Z < 0)
    {
        /* S6: */
        return 6;
    }
    /* Invalid state */
    return -1;
}

int8_t space_vector_modulation_pwm(const struct device* timer1, 
                                   const struct alpha_beta_frame_parameters* const alpBet_frame)
{
    int8_t sector = 0;
    float T1 = 0.0f; 
    float T2 = 0.0f;
    float T0 = 0.0f;
    float Tu = 0.0f;
    float Tv = 0.0f;
    float Tw = 0.0f;
    float pwm_period_ns = PWM_PERIOD_NS;
    bool inverter_enable = true;
    struct three_phase_pwm_param pwm = {0};

    sector = get_svm_hexagon_sector_num(alpBet_frame);
    if ((sector < 1) || (sector > 6))
    {
        printk("SVM error: Invalid sector %d.\n", sector);
        return -1;
    }

    /*
    * Active state order:
    *
    * S1: 001 -> 011
    * S2: 011 -> 010
    * S3: 010 -> 110
    * S4: 110 -> 101
    * S5: 101 -> 100
    * S6: 100 -> 001
    *
    * State encoding:
    * 001 : U=0 V=0 W=1
    * 011 : U=0 V=1 W=1
    * 010 : U=0 V=1 W=0
    * 110 : U=1 V=1 W=0
    * 101 : U=1 V=0 W=1
    * 100 : U=1 V=0 W=0
    */

    /* Get period for v_alpha and v_beta */
    if(sector == 1)
    {
        T1 = (pwm_period_ns/(2*VDC_VOLTS))*(3*alpBet_frame->valpha - SQRT_3_LOOKUP_VAL*alpBet_frame->vbeta);
        T2 =  (SQRT_3_LOOKUP_VAL*alpBet_frame->vbeta*pwm_period_ns)/(VDC_VOLTS);
    } else if(sector == 2)
    {
        T1 = (pwm_period_ns/(2*VDC_VOLTS))*(3*alpBet_frame->valpha + SQRT_3_LOOKUP_VAL*alpBet_frame->vbeta);
        T2 = (pwm_period_ns/(2*VDC_VOLTS))*(SQRT_3_LOOKUP_VAL*alpBet_frame->vbeta - 3*alpBet_frame->valpha);
    } else if(sector == 3)
    {
        T1 = (SQRT_3_LOOKUP_VAL*alpBet_frame->vbeta*pwm_period_ns)/(VDC_VOLTS);
        T2 = -(pwm_period_ns/(2*VDC_VOLTS))*(SQRT_3_LOOKUP_VAL*alpBet_frame->vbeta + 3*alpBet_frame->valpha);
    } else if(sector == 4)
    {
        T1 = (pwm_period_ns/(2*VDC_VOLTS))*(SQRT_3_LOOKUP_VAL*alpBet_frame->vbeta - 3*alpBet_frame->valpha);
        T2 = -(SQRT_3_LOOKUP_VAL*alpBet_frame->vbeta*pwm_period_ns)/(VDC_VOLTS);
    } else if(sector == 5)
    {
        T1 = -(pwm_period_ns/(2*VDC_VOLTS))*(SQRT_3_LOOKUP_VAL*alpBet_frame->vbeta + 3*alpBet_frame->valpha);
        T2 = (pwm_period_ns/(2*VDC_VOLTS))*(3*alpBet_frame->valpha - SQRT_3_LOOKUP_VAL*alpBet_frame->vbeta);
    } else if (sector == 6)
    {
        T1 = -(SQRT_3_LOOKUP_VAL*alpBet_frame->vbeta*pwm_period_ns)/(VDC_VOLTS);
        T2 = (pwm_period_ns/(2*VDC_VOLTS))*(SQRT_3_LOOKUP_VAL*alpBet_frame->vbeta + 3*alpBet_frame->valpha);
    }
    
    /* Accounting for residual negative value and rounding to zero */
    if(T1 < 0 && T1 > -1.0e-6f)
    {
        T1 = 0.0f;
    }
    /* Accounting for residual negative value and rounding to zero */
    if (T2 < 0 && T2 > -1.0e-6f)
    {
        T2 = 0.0f;
    }

    if(T1 < 0.0f || T2 < 0.0f)
    {
        printk("SVM error: For sector=%d, T1=%fns or T2=%fns cannot be less than zero.\n", sector, (double)T1, (double)T2);
        return -1;
    }

    T0 = pwm_period_ns - T1 - T2;

    /* Accounting for residual negative value and rounding to zero */
    if(T0 < 0.0f && T0 > -1.0e-6f)
    {
        T0 = 0.0f;
    }

    if(T0 < 0.0f)
    {
        printk("SVM error: T0=%f cannot be less than zero. Sector=%d, TS=%fns, T1=%fns, T2=%fns. \n", 
                (double)T0, sector, (double)pwm_period_ns, (double)T1, (double)T2);
        return -1;
    }
    
    /* Get period for each phase (Tu, Tv, Tw): */
    switch(sector)
    {
        case 1:
            Tu = T0/2;
            Tv = T2 + T0/2;
            Tw = T1 + T2 + T0/2;
            break;
        case 2:
            Tu = T0/2;
            Tv = T1 + T2 + T0/2;
            Tw = T1 + T0/2;
            break;
        case 3:
            Tu = T2 + T0/2;
            Tv = T1 + T2 + T0/2;
            Tw = T0/2;
            break;
        case 4:
            Tu = T1 + T2 + T0/2;
            Tv = T1 + T0/2;
            Tw = T2 + T0/2;
            break;
        case 5:
            Tu = T1 + T2 + T0/2;
            Tv = T0/2;
            Tw = T1 + T0/2;
            break;
        case 6:
            Tu = T1 + T0/2;
            Tv = T0/2;
            Tw = T2 + T0/2;
            break;
        default:
            printk("SVM error: bad sector number.\n");
            return -1;
    }

    if( (Tu < 0.0f) || (Tv < 0.0f) || (Tw < 0.0f))
    {
        printk("SVM error: Negative phase period time: Tu=%fns, Tv=%fns, Tw=%fns.\n",
             (double)Tu, (double)Tv, (double)Tw);
        return -1;
    } else if ( (Tu > pwm_period_ns) || (Tv > pwm_period_ns) || (Tw > pwm_period_ns))
    {
        printk("SVM error: Calculated phase period time cannot be larger than total pwm period: Tu=%fns, Tv=%fns, Tw=%fns, Ts=%fns .\n",
             (double)Tu, (double)Tv, (double)Tw, (double)pwm_period_ns);
        return -1;
    }

    /* Pass 3-phase ON time (dutycycle) to the PWM API */
    pwm.periodCh1PhaseU_ns = 
    pwm.periodCh2PhaseV_ns = 
    pwm.periodCh3PhaseW_ns = (uint32_t)(pwm_period_ns + 0.5f);
    pwm.pulseCh1PhaseU_ns = (uint32_t)(Tu + 0.5f);
    pwm.pulseCh2PhaseV_ns = (uint32_t)(Tv + 0.5f);
    pwm.pulseCh3PhaseW_ns = (uint32_t)(Tw + 0.5f);
    
    if(three_phase_motor_pwm_set(timer1, &pwm, inverter_enable) < 0)
    {
        printk("SVM error: 3-phase Motor pwm set failed.\n");
        return -1;
    }

    /* SVM function concluded with no issues detected */
    return 0;
}

void  dq_frame_PI_control_system(struct dq_frame_parameters* dq_frame, 
                                 float kp, float ki, float* iq_ref , float* id_ref)
{
    float err_q_flux = 0;
    float err_d_torque = 0;
    float time_elapsed = 0; /* same as loop frequency? Setup tim16 to measure the time elpased between each call? */
    static uint16_t t_init = 0;
    uint16_t t_final = 0;
    
    t_final = 0; // TODO: get time stamp
    time_elapsed = f_final - t_init;
    i_init = t_final;

    err_q_flux = iq_ref - dq_frame->i_q; 
    err_d_torque = id_ref - dq_frame->i_d;

    /* Proportional */
    prop_q = kp*err_q_flux;
    prop_d = kp*err_d_torque; 

    /* Integral */
    inte_q = ki*err_q_flux + time_elapsed*inte_q;
    inte_d = ki*err_d_torque + time_elapsed*inte_d;

    /* Summation */
    dq_frame->vq = prop_q + inte_q;
    dq_frame->vd = prop_d + inte_d;
}

int8_t foc_algorithm_loop(const struct device* timer1, const struct device* i2c_encoder, 
                          const struct device* adc1, struct adc_param* adc_config_param)
{
    int8_t res = 0;
    struct rotor_position_angle rotor_angles = {0};
    struct alpha_beta_frame_parameters alpBet_fram = {0};
    struct dq_frame_parameters dq_frame = {0};
    struct motor_3phase_current_measured uwv_frame = {0};
    struct alpha_beta_frame_parameters alpBet_frame = {0};

    while(1)
    {
        get_rotor_angles(i2c_encoder, &rotor_angles);

        get_motor_3phase_current(adc1, adc_config_param, &uwv_frame);

        get_idq_clarke_park_transformation(&(rotor_angles.angle_magFlux_rad), 
                                            &uwv_frame, 
                                            &dq_frame);

        dq_frame_PI_control_system(&dq_frame,KP, KI, iq_ref, id_ref);

        get_valpha_vbeta_inverse_park_transformation(&(rotor_angles.angle_magFlux_rad), 
                                                     &dq_frame, 
                                                     &alpBet_frame);

        res = space_vector_modulation_pwm(timer1, &alpBet_frame);
        if(res < 0)
        {
            return -1;
        }
    }
}