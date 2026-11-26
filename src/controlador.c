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
	sistema->giro = desvio.ruido_menorGiro + planta->vel_angular + BIAS;
}

void filtro_inicia(FiltroComp *f, float angulo_inicial){
    if (f == NULL)                 return FILTRO_ERRO_PARAM;
    f->angulo   = angulo_inicial;
    f->bias_est = 0.0f;
    f->alfa     = ALFA;
}

float filtro_atualiza(FiltroComp *f, float vel_angular, float ang_acc){
    if (f == NULL)                 return FILTRO_ERRO_PARAM;
    float vel_angular_corrigido = vel_angular - f->bias_est;

    /*Equação 3*/
    f->angulo = f->alfa * (f->angulo + vel_angular_corrigido * DT) + (1.0f - f->alfa) * ang_acc;
    /*Equação 4*/
    f->bias_est = f->bias_est - (ang_acc - f->angulo) * DT;

    return f->angulo;
}