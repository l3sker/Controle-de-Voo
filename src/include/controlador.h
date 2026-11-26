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
    double alfa;     /* peso do giroscópio, de 0 a 1 (regulagem fixa) */
    double angulo;   /* ângulo estimado em rad (a "memória" do filtro) */
} FiltroComp;

/* Prepara o filtro. Devolve FILTRO_OK ou FILTRO_ERRO_PARAM. */
int filtro_inicia(FiltroComp *f, double alfa, double angulo_inicial);

/* Um ciclo: lê a Leitura, atualiza o filtro e entrega o ângulo estimado
   em *angulo_saida (pode ser NULL se você só quiser atualizar). */
int filtro_atualiza(FiltroComp *f, const Leitura *leitura, double *angulo_saida);

Ruido gerar_ruido(void);

void sensor_ler(Leitura *sistema, Planta *planta);

void sensores_inicia(void);

#endif