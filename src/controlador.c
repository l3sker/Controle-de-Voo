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

int filtro_inicia(FiltroComp *f, double alfa, double angulo_inicial){
    if (f == NULL)                 return FILTRO_ERRO_PARAM;
    if (alfa < 0.0 || alfa > 1.0)  return FILTRO_ERRO_PARAM;
    f->alfa   = alfa;
    f->angulo = angulo_inicial;
    return FILTRO_OK;
}

int filtro_atualiza(FiltroComp *f, const Leitura *leitura, double *angulo_saida){
    double previsao;
    /* 1) Valida antes de mexer no estado */
    if (f == NULL || leitura == NULL) return FILTRO_ERRO_PARAM;

    /* 2) Previsao com o giroscopio: angulo antigo + giro * DT */
    previsao = f->angulo + leitura->giro * DT;

    /* 3) Mistura com o acelerometro e GUARDA o resultado na struct */
    f->angulo = f->alfa * previsao + (1.0 - f->alfa) * leitura->ang_acc;

    /* 4) Entrega o angulo estimado */
    if (angulo_saida != NULL) *angulo_saida = f->angulo;
    return FILTRO_OK;
}