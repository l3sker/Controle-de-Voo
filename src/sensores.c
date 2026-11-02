#include "sensores.h"
#include "planta.h"
#include "config.h"
#include <stdlib.h>
#include <stdio.h>
#include <time.h>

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

void sensor_ler(Leitura *sistema, Planta *planta){
	Ruido desvio;
	desvio = gerar_ruido();
	sistema->ang_acc = desvio.ruido_maiorAcc + planta->ang_inclinacaoGraus;
	sistema->giro = desvio.ruido_menorGiro + planta->vel_angular + BIAS;
}

void sensores_inicia(void){
	srand(time(NULL));
}