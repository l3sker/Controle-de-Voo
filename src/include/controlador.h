#ifndef CONTROLADOR_H
#define CONTROLADOR_H
#include "planta.h"

#define FILTRO_OK          0
#define FILTRO_ERRO_PARAM -1
#define PID_OK             0
#define PID_ERRO_PARAM    -1

typedef struct {
    double vel_angular;     /* velocidade angular medida (rad/s) */
    double ang_acc;  /* ângulo medido pelo acelerômetro (rad) */
} Leitura;

typedef struct {
    double ruido_menorGiro;
    double ruido_maiorAcc;
} Ruido;

typedef struct {
    double angulo;    /* ângulo estimado (rad) */
    double bias_est;  /* bias estimado do giroscópio (rad/s) */
    double alfa;      /* peso do giroscópio, entre 0 e 1 */
} FiltroComp;

int filtro_inicia(FiltroComp *f, double alfa, double angulo_inicial);
int filtro_atualiza(FiltroComp *f, const Leitura *leitura, double dt, double *angulo_saida, double *vel_angular_corrigida);

Ruido gerar_ruido(void);
void sensor_ler(Leitura *sistema, Planta *planta);
void sensores_inicia(void);

typedef struct {
    double kp;        /* ganho proporcional (N/rad) */
    double ki;        /* ganho integral (N/(rad.s)) */
    double kd;        /* ganho derivativo (N.s/rad) */
    double integral;  /* soma acumulada do erro (rad.s) */
} Pid;

int pid_inicia(Pid *p, double kp, double ki, double kd);
int pid_calcula(Pid *p, double desejado, double medido, double vel_angular, double dt, double *delta);

#endif