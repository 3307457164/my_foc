#ifndef __MOTOR_CONFIG_H__
#define __MOTOR_CONFIG_H__

#define MOTOR_POLE_PAIRS  7			/*电机极对数*/
#define MOTOR_LD          1.5e-3f   /* d轴电感1.5mH */
#define MOTOR_LQ          1.5e-3f   /* q轴电感1.5mH */
#define MOTOR_RS  		  10.1f		/*电机相电阻*/

/* 标准 q 轴方程，稳态且 id=0 时反电动势项为 ωe·ψf = ωm·p·ψf = ωm·Ke，
   即反电动势相电压幅值(V) = EMF_KE × 机械角速度ωm(rad/s) */
#define EMF_KE  0.0796f   /* 反电动势常数(V·s/rad，按机械角速度计)：对应 8.336 mV/rpm
                             1 rpm = 2π/60 = 0.10472 rad/s，0.0796 × 0.10472 = 0.008336 V/rpm */

#endif