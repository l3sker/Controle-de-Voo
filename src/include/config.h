/*Dimensões e parâmetros do drone*/
#ifndef CONFIG_H
#define CONFIG_H

#define MASSA     1.121 /*Massa do drone em kg*/
#define I_ARF     0.0082 /*Momento de inércia do drone em kg.m² do eixo*/
#define D_BRACO   0.0879 /*Metade da distância entre os motores do drone em metros*/
#define B_AMORT   0.01 /*Coeficiente de amortecimento do drone em N·m·s/rad*/
#define DT        0.005 /*Passo de tempo da simulação em segundos*/
#define ALFA      0.98 /*Peso do giroscópio no filtro complementar (0 a 1)*/
#define PI_C      3.1415926535 /*Valor de pi*/
#define F_EQUIL    5.5 /*Força de motor do drone em N*/
#define F_MAX     10.22 /*Força máxima de motor do drone em N*/
#define DELTA_MAX  4.72 /*Delta máximo de força do motor do drone em N*/
#define BIAS       0.06 /*Bias do giroscópio em rad/s*/
#define RUIDOMAX_GIROSCOPIO	    0.015 /*Ruído máximo do giroscópio em rad/s*/
#define RUIDOMAX_ACELEROMETRO	0.15  /*Ruído máximo do acelerômetro em radianos*/

#endif