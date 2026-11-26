#ifndef CONTROLADOR_H
#define CONTROLADOR_H
#include "planta.h"

#define FILTRO_OK          0
#define FILTRO_ERRO_PARAM -1

typedef struct{
	double giro; 
    double ang_acc;
} Leitura; 

typedef struct{
	double ruido_menorGiro;
	double ruido_maiorAcc;
} Ruido;

typedef struct {
    float angulo;    
    float bias_est;  
    float alfa;      
} FiltroComp;

void  filtro_inicia(FiltroComp *f, float angulo_inicial);
float filtro_atualiza(FiltroComp *f, float vel_angular, float ang_acc);

Ruido gerar_ruido(void);

void sensor_ler(Leitura *sistema, Planta *planta);

void sensores_inicia(void);

#endif