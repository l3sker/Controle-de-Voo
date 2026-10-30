#ifndef SENSORES_H
#define SENSORES_H

typedef struct{
	double ang_inclinacao; 
    double vel_angular;
} Leitura;

typedef struct{
	double ruido_menorGiro;
	double ruido_maiorAcc;
} Ruido;

Ruido gerar_ruido(void);
void sensor_ler(Leitura *sistema);
void sensores_inicia(Leitura *sistema, double ang_inicial);

#endif