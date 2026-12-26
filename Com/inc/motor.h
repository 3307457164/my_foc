#ifndef __MOTOR_CONFIG_H__
#define __MOTOR_CONFIG_H__

#define MOTOR_POLE_PAIRS  7			/*电机极对数*/
#define MOTOR_LD          1.5e-3f   /* d轴电感1.5mH */
#define MOTOR_LQ          1.5e-3f   /* q轴电感1.5mH */
#define MOTOR_RS  		  10.1f		/*电机相电阻*/

/* 标准 q 轴方程，稳态且 id=0 时反电动势项为 ωe·ψf = ωm·p·ψf = ωm·Ke，
   即反电动势相电压幅值(V) = EMF_KE × 机械角速度ωm(rad/s) */
#define EMF_KE  0.0515f   /* 反电动势常数(V·s/rad，按机械角速度计)：对应 5.39 mV/rpm
                             实测值：600rpm 空载稳态 vq 均值 3.3845V、iq 均值 0.0146A，
                             (vq − Rs·iq)/rpm = 0.00539 V/rpm，λm = Ke/7 ≈ 7.36mWb
                             (vq 为 PI 输出未含死区补偿，加回约 0.17V 死区补偿则约 5.67mV/rpm)
                             商家给定：按额定 14.4V/1800rpm 估算 8.336mV/rpm(0.0796)，实测只有其 65%，不采用
                             1 rpm = 2π/60 = 0.10472 rad/s，0.0515 × 0.10472 = 0.00539 V/rpm */

#endif