#include "planta.h"
#include "config.h"
/*Inicialização do drone*/
void planta_inicia(Planta *planta, double ang_inicial){
    ang_inicial *= PI_C/180; /*Converte para radianos*/
	planta->vel_angular = 0; /*Começa parado*/
	planta->ang_inclinacao = ang_inicial;
	planta->ang_inclinacaoGraus = ang_inicial * 180/PI_C; /*Converte para graus*/
}
/*Relaciona o pid com o sistema de motor*/
Forca planta_empuxo(double delta){
    Forca f;
    if(delta < -DELTA_MAX){ /*Saturação em relação ao delta máximo físico*/
        delta = -DELTA_MAX;
    }else if(delta > DELTA_MAX){
        delta = DELTA_MAX;
    }
    f.f1 = F_EQUIL + delta;
    f.f2 = F_EQUIL - delta;
    return f;
}
/*Atualiza o estado do drone a cada passo de tempo usando as equações do movimento*/
void planta_passo(Planta *sistema, double t_perturbacao, double delta){
	double t_controle, ac_angular; /*Torque de controle e aceleração angular*/
	if(delta < -DELTA_MAX){ /*Saturação em relação ao delta máximo físico*/
        delta = -DELTA_MAX;
    }else if(delta > DELTA_MAX){
        delta = DELTA_MAX;
		}
	t_controle = 2 * D_BRACO * delta;
	ac_angular=(t_controle + t_perturbacao - B_AMORT*sistema->vel_angular)/I_ARF;
	sistema->vel_angular += ac_angular*DT;
	sistema->ang_inclinacao += sistema->vel_angular*DT;
    sistema->ang_inclinacaoGraus = sistema->ang_inclinacao * 180/PI_C; /*Converte para graus*/ 
}