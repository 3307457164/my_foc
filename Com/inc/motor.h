#ifndef __MOTOR_CONFIG_H__
#define __MOTOR_CONFIG_H__

#define MOTOR_POLE_PAIRS  7			/*电机极对数*/
#define MOTOR_LD          1.5e-3f   /* d轴电感1.5mH */
#define MOTOR_LQ          1.5e-3f   /* q轴电感1.5mH */
#define MOTOR_RS  		  10.1f		/*电机相电阻*/

/*标准q轴方程速度稳定电流不变，且给id为0时，反电动势那一项可以简化为ωe*ψm这个又可以等为ωm*极对数*ψ 最后化为一个系数ωm*一个系数Ke*/
#define EMF_KE  0.0796f   /* 反电动势常数：V·s/rad，对应 1.885mV/rpm    1 rpm = 2π/60 = 0.10472 rad/s EMF_KE × 0.10472 = 0.001885V*/

#endif