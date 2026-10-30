#include "sensores.h"
#include "config.h"
#include <stdlib.h>

Ruido gerar_ruido(void){
	Ruido gerador;
	
    float min = -RUIDOMAX_GIROSCOPIO;
    float max = RUIDOMAX_GIROSCOPIO;
    
    gerador.ruido_menorGiro = min + ((float)rand() / RAND_MAX) * (max - min);
    
	min = -RUIDOMAX_ACELEROMETRO;
    max = RUIDOMAX_ACELEROMETRO;
    
    gerador.ruido_maiorAcc = min + ((float)rand() / RAND_MAX) * (max - min);
    return gerador;
}

void sensor_ler(Leitura *sistema){
	Ruido desvio;
	desvio = gerar_ruido();
	sistema->ang_inclinacao += desvio.ruido_maiorAcc;
	sistema->vel_angular += desvio.ruido_menorGiro + BIAS;
}

void sensores_inicia(Leitura *sistema, double ang_inicial){
	ang_inicial *= PI_C/180; /*Converte para radianos*/
	sistema->vel_angular = 0; /*Começa parado*/
	sistema->ang_inclinacao = ang_inicial;
}