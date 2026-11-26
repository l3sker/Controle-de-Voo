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