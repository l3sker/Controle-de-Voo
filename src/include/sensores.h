#ifndef SENSORES_H
#define SENSORES_H
#include "planta.h"

typedef struct{
	double giro; 
    double ang_acc;
} Leitura; 

typedef struct{
	double ruido_menorGiro;
	double ruido_maiorAcc;
} Ruido;

Ruido gerar_ruido(void);
void sensor_ler(Leitura *sistema, Planta *planta);
void sensores_inicia(void);

#endif