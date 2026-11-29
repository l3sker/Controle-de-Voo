#ifndef SIMULACAO_H
#define SIMULACAO_H

#include <stdio.h>

#define SIM_OK 0
#define SIM_ERRO_PARAM 1

typedef struct {
    double ang_inicial;   
    double desejado;      
    double pert_b;        /* N.m */
    double pert_a;        /* N.m por segundo */
    double pert_t_ini;    /* s */
    double pert_t_fim;    /* s */
    double pert_min;      /* N.m, limite inferior */
    double pert_max;      /* N.m, limite superior */
    double t_total;       /* s */
} Cenario;

typedef struct {
    double kp, ki, kd;
    double custo; 
} Ganhos;

typedef struct {
    double itae;   
    double pico;       
    int instavel;      /* 1 se passou de 60 graus */
    double iae;     
} Metricas;

double perturbacao(const Cenario *c, double t);
int simula(const Cenario *c, const Ganhos *g, FILE *csv, Metricas *m);
int autotune(Ganhos *melhor);
double autotune_custo(double kp, double ki, double kd);

#endif