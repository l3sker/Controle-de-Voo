/*Planta representa o estado do drone durante cada tempo da simulação*/
#ifndef PLANTA_H
#define PLANTA_H
/*O angulo determina o estado e a velocidade a direção do drone*/
typedef struct {
    double ang_inclinacao; /*Angulo de inclinação do drone em radianos*/
    double vel_angular; /*Velocidade angular do drone em radianos por segundo*/
    double ang_inclinacaoGraus; /*Angulo de inclinação do drone em graus*/
} Planta;

/*Forças 1 e 2 dos respectivos motores do drone*/
typedef struct{
    double f1;
    double f2;
} Forca;

void planta_inicia(Planta *planta, double ang_inicial); /*angulo inicial em graus*/
Forca planta_empuxo(double delta); /*Forças dos motores em N*/
void planta_passo(Planta *sistema, double t_perturbacao, double delta); /*Passo de tempo da simulação em segundos*/

#endif