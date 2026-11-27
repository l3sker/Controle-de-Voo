#include "planta.h"
#include "config.h"
#include <stdlib.h>
#include <time.h>
#include "controlador.h"

Ruido gerar_ruido(void){
	Ruido gerador;
    double min = -RUIDOMAX_GIROSCOPIO;
    double max = RUIDOMAX_GIROSCOPIO;

    gerador.ruido_menorGiro = min + ((double)rand() / RAND_MAX) * (max - min);

	min = -RUIDOMAX_ACELEROMETRO;
    max = RUIDOMAX_ACELEROMETRO;

    gerador.ruido_maiorAcc = min + ((double)rand() / RAND_MAX) * (max - min);
    return gerador;
}

void sensores_inicia(void){
	srand(time(NULL));
}

void sensor_ler(Leitura *sistema, Planta *planta){
	Ruido desvio;
	desvio = gerar_ruido();
	sistema->ang_acc = desvio.ruido_maiorAcc + planta->ang_inclinacao;
	sistema->vel_angular = desvio.ruido_menorGiro + planta->vel_angular + BIAS;
}

int filtro_inicia(FiltroComp *f, double alfa, double angulo_inicial){
    if (f == NULL) return FILTRO_ERRO_PARAM;
    if (!(alfa > 0.0 && alfa < 1.0)) return FILTRO_ERRO_PARAM; 

    f->angulo   = angulo_inicial;
    f->bias_est = 0.0;
    f->alfa     = alfa;
    return FILTRO_OK;
}

int filtro_atualiza(FiltroComp *f, const Leitura *leitura, double dt, double *angulo_saida, double *vel_angular_corrigida){
    double vel_angular_corr;

    if (f == NULL || leitura == NULL || angulo_saida == NULL) return FILTRO_ERRO_PARAM;
    if (!(dt > 0.0)) return FILTRO_ERRO_PARAM;

    vel_angular_corr = leitura->vel_angular - f->bias_est;

    /*Equação 3*/
    f->angulo = f->alfa * (f->angulo + vel_angular_corr * dt) + (1.0 - f->alfa) * leitura->ang_acc;

    /*Equação 4*/
    f->bias_est = f->bias_est - (leitura->ang_acc - f->angulo) * dt;

    /*Saídas */
    *angulo_saida = f->angulo;
    if (vel_angular_corrigida != NULL) *vel_angular_corrigida = vel_angular_corr;
    return FILTRO_OK;
}

int pid_inicia(Pid *p, double kp, double ki, double kd){
    if (p == NULL) return PID_ERRO_PARAM;
    if (kp < 0.0 || ki < 0.0 || kd < 0.0) return PID_ERRO_PARAM;

    p->kp = kp;
    p->ki = ki;
    p->kd = kd;
    p->integral = 0.0;
    return PID_OK;
}

int pid_calcula(Pid *p, double desejado, double medido, double vel_angular, double dt, double *delta){
    double erro, integral_nova;
    double termo_p, termo_i, termo_d, saida;

    if (p == NULL || delta == NULL || !(dt > 0.0)) return PID_ERRO_PARAM;

    erro = desejado - medido;

    /* Ação proporcional*/
    termo_p = p->kp * erro;

    /* Ação integral*/
    integral_nova = p->integral + erro * dt;
    termo_i = p->ki * integral_nova;

    /* Ação derivativa*/
    termo_d = -p->kd * vel_angular;

    /* Soma das três ações */
    saida = termo_p + termo_i + termo_d;

    /* Saturação e anti-windup: só guarda a integral se a saída não saturou */
    if (saida > DELTA_MAX)       saida = DELTA_MAX;
    else if (saida < -DELTA_MAX) saida = -DELTA_MAX;
    else                         p->integral = integral_nova;

    *delta = saida;
    return PID_OK;
}