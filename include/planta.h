/*Planta representa o estado do drone durante cada tempo da simulação*/
#ifndef PLANTA_H
#define PLANTA_H

/*O angulo determina o estado e a velocidade a direção do drone*/
typedef struct {
    double ang_inclinacao; /*Angulo de inclinação do drone em radianos*/
    double vel_angular; /*Velocidade angular do drone em radianos por segundo*/
} Planta;

int planta_inicia(){
     
}

#endif