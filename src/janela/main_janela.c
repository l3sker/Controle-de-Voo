#include <stdio.h>
#include "raylib.h"
#include "rlgl.h"

#define RAYGUI_IMPLEMENTATION
#include "raygui.h"

#include "config.h"
#include "planta.h"
#include "controlador.h"
#include "simulacao.h"

#define LARGURA    900
#define ALTURA     600
#define N_CAMPOS   7
#define FUNDO      ((Color){70, 76, 90, 255})   /* fundo da cena 3D */
#define VELOCIDADE 0.25   /* 1.0 = tempo real, 0.25 = camera lenta */

typedef enum { ENTRADA, SIMULACAO } Estado;

/* drone em 3D com o centro na origem; o nariz aponta para +X */
static void desenha_drone(void){
    Color branco = {240, 240, 240, 255};
    Color preto  = {25, 25, 28, 255};

    DrawCube((Vector3){0, 0.15f, 0}, 1.8f, 0.5f, 1.1f, branco);            /* corpo */
    DrawCubeWires((Vector3){0, 0.15f, 0}, 1.8f, 0.5f, 1.1f, GRAY);
    DrawSphere((Vector3){0.9f, 0.2f, 0}, 0.09f, DARKGRAY);                 /* sensor frontal */

    for (int sx = -1; sx <= 1; sx += 2){
        for (int sz = -1; sz <= 1; sz += 2){
            float mx = sx * 1.5f, mz = sz * 1.7f;
            DrawCylinderEx((Vector3){sx * 0.6f, 0.15f, sz * 0.5f},
                           (Vector3){mx, 0.15f, mz}, 0.08f, 0.06f, 8, branco);   /* braco */
            DrawCylinder((Vector3){mx, 0.1f, mz}, 0.17f, 0.2f, 0.28f, 12, DARKGRAY);  /* motor */
            DrawCube((Vector3){mx, 0.42f, mz}, 1.5f, 0.03f, 0.14f, preto);           /* helice */
            if (sx > 0)
                DrawSphere((Vector3){mx, 0.1f, sz * 1.88f}, 0.07f, RED);             /* LED */
        }
    }
}

int main(void){
    /* autoajuste antes de abrir a janela */
    Ganhos g;
    if (autotune(&g) != 0){
        printf("Erro no autoajuste\n");
        return 1;
    }
    printf("Autoajuste: Kp=%.3f Ki=%.3f Kd=%.3f custo=%.4f\n", g.kp, g.ki, g.kd, g.custo);

    /* ordem: 0=b, 1=a, 2=t_ini, 3=t_fim, 4=minimo, 5=maximo, 6=ang_ini */
    const char *nomes[N_CAMPOS]    = {"b", "a", "t_ini", "t_fim", "minimo", "maximo", "ang_ini"};
    const char *unidades[N_CAMPOS] = {"N.m", "N.m/s", "s", "s", "N.m", "N.m", "graus"};
    char  texto[N_CAMPOS][32] = {"0.0", "0.3", "1.0", "3.0", "-1.0", "1.0", "0.0"};
    float valor[N_CAMPOS]     = {0.0f, 0.3f, 1.0f, 3.0f, -1.0f, 1.0f, 0.0f};
    bool  editando[N_CAMPOS]  = {false};

    const char *erro = "";
    Estado estado = ENTRADA;

    /* variaveis da simulacao */
    Cenario    c = {0};
    Planta     planta;
    Leitura    leitura;
    FiltroComp filtro;
    Pid        pid;
    double t = 0.0, delta = 0.0, acumulador = 0.0, tau = 0.0;
    double ang_est = 0.0, vel_corr = 0.0;
    FILE  *csv = NULL;

    /* camera 3D: vista lateral com um pouco de frente e de cima */
    Camera3D cam = {0};
    cam.position = (Vector3){4.0f, 3.0f, 8.5f};
    cam.target = (Vector3){0.0f, 0.0f, 0.0f};
    cam.up = (Vector3){0.0f, 1.0f, 0.0f};
    cam.fovy = 45.0f;
    cam.projection = CAMERA_PERSPECTIVE;

    SetConfigFlags(FLAG_MSAA_4X_HINT);   /* suaviza as bordas do drone */
    InitWindow(LARGURA, ALTURA, "Drone - arfagem");
    SetTargetFPS(30);

    while (!WindowShouldClose()){
        BeginDrawing();
        ClearBackground(estado == ENTRADA ? RAYWHITE : FUNDO);

        if (estado == ENTRADA){
            DrawText("Perturbacao no drone", 250, 50, 24, BLACK);
            DrawText(TextFormat("Os motores seguram ate %.2f N.m", 2.0 * D_BRACO * DELTA_MAX),
                     250, 85, 20, GRAY);

            for (int i = 0; i < N_CAMPOS; i++){
                int y = 120 + i * 45;
                DrawText(nomes[i], 250, y + 7, 20, BLACK);
                if (GuiValueBoxFloat((Rectangle){380, y, 120, 30}, "", texto[i], &valor[i], editando[i]))
                    editando[i] = !editando[i];
                DrawText(unidades[i], 515, y + 7, 20, GRAY);
            }

            if (GuiButton((Rectangle){380, 440, 120, 35}, "Iniciar")) {
                erro = "";
                if (!(valor[2] >= 0.0f))
                    erro = "Erro: t_ini nao pode ser negativo";
                else if (!(valor[3] > valor[2]))
                    erro = "Erro: t_fim deve ser maior que t_ini";
                else if (!(valor[4] < valor[5]))
                    erro = "Erro: minimo deve ser menor que maximo";
                else if (!(valor[6] >= -60.0f && valor[6] <= 60.0f))
                    erro = "Erro: ang_ini deve ficar entre -60 e 60 graus";
                else if ((csv = fopen("dados/teste_janela.csv", "w")) == NULL)
                    erro = "Erro: nao foi possivel criar dados/teste_janela.csv";
                else{
                    fprintf(csv, "tempo,angulo_real,angulo_estimado,desejado,delta,perturbacao\n");

                    /* monta o cenario e prepara a simulacao */
                    c.pert_b     = valor[0];
                    c.pert_a     = valor[1];
                    c.pert_t_ini = valor[2];
                    c.pert_t_fim = valor[3];
                    c.pert_min   = valor[4];
                    c.pert_max   = valor[5];

                    sensores_inicia();
                    planta_inicia(&planta, valor[6]);
                    filtro_inicia(&filtro, ALFA, planta.ang_inclinacao);
                    pid_inicia(&pid, g.kp, g.ki, g.kd);
                    t = 0.0;
                    delta = 0.0;
                    acumulador = 0.0;

                    estado = SIMULACAO;
                }
            }

            DrawText(erro, 250, 490, 20, RED);
        }
        else{
            /* cofre de tempo: um passo de fisica a cada DT */
            acumulador += GetFrameTime() * VELOCIDADE;
            while (acumulador >= DT){
                tau = perturbacao(&c, t);
                sensor_ler(&leitura, &planta);
                filtro_atualiza(&filtro, &leitura, DT, &ang_est, &vel_corr);
                pid_calcula(&pid, 0.0, ang_est, vel_corr, DT, &delta);
                fprintf(csv, "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
                        t, planta.ang_inclinacaoGraus, ang_est / GRAUS_RADIANOS, 0.0, delta, tau);
                planta_passo(&planta, tau, delta);
                t += DT;
                acumulador -= DT;
            }

            BeginMode3D(cam);
                rlPushMatrix();                      /* chao (grade) um pouco abaixo do drone */
                rlTranslatef(0, -2.0f, 0);
                DrawGrid(24, 1.0f);
                rlPopMatrix();

                DrawLine3D((Vector3){-6, 0, 0}, (Vector3){6, 0, 0}, LIGHTGRAY);   /* horizonte */

                rlPushMatrix();                      /* angulo positivo = nariz para cima */
                rlRotatef((float)planta.ang_inclinacaoGraus, 0, 0, 1);
                desenha_drone();
                rlPopMatrix();
            EndMode3D();

            DrawText(TextFormat("Angulo real: %.2f graus", planta.ang_inclinacaoGraus),
                     20, 20, 30, WHITE);
            DrawText(TextFormat("Perturbacao: %.2f N.m", tau), 20, 60, 30, WHITE);
        }

        EndDrawing();
    }

    if (csv != NULL) fclose(csv);
    CloseWindow();
    return 0;
}