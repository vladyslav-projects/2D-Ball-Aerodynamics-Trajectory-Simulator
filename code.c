#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <math.h>

#ifdef _WIN32
#include <windows.h>
#endif

#define N 30
#define M 150
#define PI 3.14159265358979323846

typedef double db ;

static const uint8_t BRAILLE_MAP[4][2] = {
    {0x01, 0x08},
    {0x02, 0x10},
    {0x04, 0x20},
    {0x40, 0x80}
};

typedef struct {
    db x;                        // Horizontal position (m)
    db y;                        // Vertical position / height (m)
    db v;                        // Vertical velocity (m/s)
    db h;                        // Horizontal velocity (m/s)
    db accel_v;                  // Vertical acceleration (m/s^2)
    db accel_h;                  // Horizontal acceleration (m/s^2)
    db sp;                       // Angular velocity / spin rate (rad/s)
    db m;                        // Mass (kg)
    db r;                        // Radius (m)
    db d_c;                      // Current drag coefficient (dimensionless)
    db d_c_low;                  // Subcritical / low-speed drag coefficient (dimensionless)
    db d_c_high;                 // Supercritical / high-speed drag coefficient (dimensionless)
    db critical_Reynolds_number; // Critical Reynolds number for drag crisis (dimensionless)
    db A;                        // Cross-sectional / frontal area (m^2)
    db asymn_c;                  // Asymmetry / aerodynamic torque coefficient (dimensionless)
    db angle_floor;              // Trajectory angle relative to the ground (rad)
    db e;                        // Coefficient of restitution (dimensionless)
    db mu;                       // Coefficient of sliding friction (dimensionless)
} BALL;

typedef struct {
    db v;
    db h;
} V;

typedef struct {
    BALL ball ;
    double time ;
    int count ;
    double* min_points ;
    double* max_points ;
}ZERO;

void set_pixel(uint8_t canvas[N][M], int px, int py) {
    if(px < 0 || px >= M * 2 ||
       py < 0 || py >= N * 4)
        return;

    int col = px / 2;
    int row = py / 4;

    canvas[row][col] |= BRAILLE_MAP[py % 4][px % 2];
}

void print_braille_unicode(uint32_t codepoint) {
    // Encode U+2800..U+28FF as 3-byte UTF-8
    putchar(0xE0 | ((codepoint >> 12) & 0x0F));
    putchar(0x80 | ((codepoint >> 6) & 0x3F));
    putchar(0x80 | (codepoint & 0x3F));
}


void calc(BALL* ball, V velocity_wind, db force, db angle, db time_force_applied, db air_density, db dynamic_viscosity, db G, db* t, db dt) 
{ 
    
    V F_throw = {0, 0};

    db applied_dt = 0.0 ;
    if(*t < time_force_applied){
        applied_dt = time_force_applied - *t;

        if(applied_dt > dt)
        applied_dt = dt;
    }
    F_throw.v = force * sin(angle);
    F_throw.h = force * cos(angle);
    db F_gravity = -(ball->m) * G ;

    ball->v += (F_throw.v / ball->m) * applied_dt;
    ball->h += (F_throw.h / ball->m) * applied_dt;

    V r_velocity = {ball->v - velocity_wind.v , ball->h - velocity_wind.h}  ; 

    db t_V = sqrt((ball->h * ball->h) +  (ball->v * ball->v)) ; // total Velocity
    db t_r_V = sqrt((r_velocity.h * r_velocity.h) +  (r_velocity.v * r_velocity.v));

    V D_F = {0, 0} ;
    V M_F = {0, 0} ;

    db Aerodynamic_Torque = 0.5 * air_density * t_r_V * t_r_V * ball->A * ball->r * ball->asymn_c ;
    db Moment_of_Inertia = 2.0/5.0 * ball->m * ball->r * ball->r ;
    db Angular_acceleration = Aerodynamic_Torque / Moment_of_Inertia ;

    ball->sp += (Angular_acceleration * dt) ;
    if(t_r_V>0){
    ball->d_c = ball->d_c_high + (ball->d_c_low - ball->d_c_high) / (1 + exp(((air_density * t_r_V * 2 * ball->r / dynamic_viscosity)-ball->critical_Reynolds_number)/30000.0)) ;
    db Drag_Force = 0.5 * air_density * t_r_V * t_r_V * ball->d_c * ball->A ;
    D_F.v = -(Drag_Force) * (r_velocity.v / t_r_V) ;
    D_F.h = -(Drag_Force) * (r_velocity.h / t_r_V);
    
    db total_Magnus_Force = 0.5 * air_density * ball->A * ball->r * ball->sp * t_r_V ;
    M_F.v = (total_Magnus_Force * (r_velocity.h / t_r_V)) ;
    M_F.h = -(total_Magnus_Force * (r_velocity.v / t_r_V)) ;
    }
    V total_force = {(D_F.v + M_F.v + F_gravity), (D_F.h + M_F.h)};

    ball->accel_v = (total_force.v / ball->m);
    ball->accel_h = (total_force.h / ball->m);

    ball->v += (ball->accel_v * dt) ;
    ball->h += (ball->accel_h * dt) ;

    ball->y += (ball->v * dt) ;
    ball->x += (ball->h * dt) ;

    *t += dt ;

    ball->angle_floor = atan2(ball->v, ball->h) ;

    if(ball->y <= ball->r){ 
        ball->y = ball->r ;
        db h = ball->h + ball->r * ball->sp ;
        db Impulse = ball->m*(1.0+ball->e)* fabs(ball->v); 
        db tangential_impulse = -(h / ((1.0/ball->m)+(ball->r * ball->r / Moment_of_Inertia))) ;
        db max_friction = ball->mu * Impulse;
        db impulse2 = fmax( fmin(tangential_impulse, max_friction),  -max_friction);
        ball->sp+= (ball->r*impulse2) / Moment_of_Inertia ;
        ball->h += impulse2 / ball->m ;
        ball->v = ball->e * -(ball->v) ;
    }
}

void process(BALL ball, db time, _Bool print, int temp, db scale){
    static ZERO point[2] = {0.0} ;
    point[temp % 2].ball = ball ; 
    static _Bool was_on_ground = 0;
    static _Bool was_on_max_point = 0;
    static uint8_t POS[N][M] = {0};

    int row = (N*4) - 1 - ( lround(ball.y * 4.0 * scale) );
    int col = M + ( lround(ball.x * 4.0 * scale));

    set_pixel(POS, col, row) ;

    static int count = 0 ;
    static int count2 = 0 ;
    static ZERO min_points[M] ;
    static ZERO max_points[M] ;
    static db max_vel ;

    db current_vel = hypot(point[temp%2].ball.v, point[temp%2].ball.h);
    if(temp == 0)
        max_vel = current_vel;
    

    if(current_vel>max_vel)
        max_vel = current_vel;
    

    if(ball.y == ball.r){
        if(!was_on_ground){
            ZERO min_point = {ball, time , count} ;
            min_points[count] = min_point ;
            count++ ; 
            was_on_ground = 1 ;
        }
    }else if(ball.y > ball.r && point[(temp%2)^1].ball.v>0.0&&(point[(temp%2)]).ball.v<=0.0){
        ZERO max_point = {ball, time , count2} ;
        max_points[count2] = max_point ;
        count2++;
    }if(ball.y > ball.r && was_on_ground){
        was_on_ground = 0 ;
    }


    if (print) {
        #ifdef _WIN32
        SetConsoleOutputCP(CP_UTF8); // Ensures Windows prints Braille instead of garbage symbols
    #endif
        for (int i = 0; i < N; i++) {
            for (int j = 0; j < M; j++) {
                if (POS[i][j] == 0) {
                    putchar(' '); 
                } else {
                    uint32_t codepoint = 0x2800 + POS[i][j];
                    putchar(0xE0 | ((codepoint >> 12) & 0x0F));
                    putchar(0x80 | ((codepoint >> 6) & 0x3F));
                    putchar(0x80 | (codepoint & 0x3F));
                }
            }
            putchar('\n');
        }
        for(int k = 0; k < count; k++)
            printf("zero point number %d: x = %.8lfm, y = %.8lfm, v_velocity = %.8lfm/s, h_velocity = %.8lfm/s, rotation = %.8lfrad/sec time = %.8lfs \n", k+1, min_points[k].ball.x, min_points[k].ball.y,
             min_points[k].ball.v, min_points[k].ball.h, min_points[k].ball.sp, min_points[k].time);
        for(int k = 0; k < count2; k++)
            printf("max point number %d: x = %.8lfm, y = %.8lfm, v_velocity = %.8lfm/s, h_velocity = %.8lfm/s, rotation = %.8lfrad/sec time = %.8lfs \n", k+1, max_points[k].ball.x, max_points[k].ball.y,
             max_points[k].ball.v, max_points[k].ball.h, max_points[k].ball.sp, max_points[k].time);

        printf("\nend x = %.2lf , end y = %.2lf, max_velocity = %.4lfm/s calculated %d times", ball.x, ball.y, max_vel, temp);
    }
}

int main()
{
    db dt ;
    db G ;
    db force_application_time ;
    db angle ;
    db throwing_force;
    db gas_density ; 
    db gas_dynamic_viscosity ;
    db time = 0 ;
    long long int temp = 0;
    BALL ball;
    ball.x = 0; 
    ball.v = 0.0;
    ball.h = 0.0;
    int sdin ;
    
    printf("\nSelect an option.\n1 -> Choose from the presets\n2 -> Write all the specifications manually\n\n");
    if(scanf("%d", &sdin) != 1 || sdin > 2 || sdin < 1 )
        return 1;

if (sdin == 1) {
    printf("\nChoose a ball:\n"
           "1 -> Baseball\n"
           "2 -> Basketball\n"
           "3 -> Golf Ball\n"
           "4 -> Volleyball\n"
           "5 -> Ping-Pong Ball\n\n");

    if (scanf("%d", &sdin) != 1 || sdin < 1 || sdin > 5)
        return 1;

    switch (sdin) {
        case 1: // Baseball
            ball.m = 0.145;
            ball.r = 0.0366;
            ball.d_c = 0.35;
            ball.d_c_low = 0.50;
            ball.d_c_high = 0.28;
            ball.critical_Reynolds_number = 160000.0;
            ball.asymn_c = 0.0020;
            ball.e = 0.52;
            ball.mu = 0.45;
            break;

        case 2: // Basketball
            ball.m = 0.620;
            ball.r = 0.1200;
            ball.d_c = 0.50;
            ball.d_c_low = 0.52;
            ball.d_c_high = 0.30;
            ball.critical_Reynolds_number = 180000.0;
            ball.asymn_c = 0.0010;
            ball.e = 0.82;
            ball.mu = 0.55;
            break;

        case 3: // Golf Ball
            ball.m = 0.0459;
            ball.r = 0.02135;
            ball.d_c = 0.25;
            ball.d_c_low = 0.50;
            ball.d_c_high = 0.22;
            ball.critical_Reynolds_number = 60000.0;
            ball.asymn_c = 0.0005;
            ball.e = 0.78;
            ball.mu = 0.35;
            break;

        case 4: // Volleyball
            ball.m = 0.270;
            ball.r = 0.1050;
            ball.d_c = 0.30;
            ball.d_c_low = 0.48;
            ball.d_c_high = 0.24;
            ball.critical_Reynolds_number = 210000.0;
            ball.asymn_c = 0.0015;
            ball.e = 0.76;
            ball.mu = 0.35;
            break;

        case 5: // Ping-Pong Ball
            ball.m = 0.0027;
            ball.r = 0.0200;
            ball.d_c = 0.47;
            ball.d_c_low = 0.47;
            ball.d_c_high = 0.20;
            ball.critical_Reynolds_number = 250000.0;
            ball.asymn_c = 0.0002;
            ball.e = 0.88;
            ball.mu = 0.22;
            break;
    }printf("\nChoose a planet:\n"
           "1 -> Earth\n"
           "2 -> Moon\n"
           "3 -> Mars\n"
           "4 -> Saturn\n"
           "5 -> Sun\n\n");
    if (scanf("%d", &sdin) != 1 || sdin < 1 || sdin > 5)
        return 1;

    switch (sdin)
    {
    case 1:
        G = 9.81 ;
        break;
    case 2:
        G = 1.62 ;
        break;
    case 3:
        G = 3.71 ;
        break;
    case 4:
        G = 10.44 ;
        break;
    case 5:
        G = 274 ;
        break;
 }printf("\nChoose a gas:\n"
           "1 -> Air\n"
           "2 -> Helium\n"
           "3 -> Carbon Dioxide\n"
           "4 -> Mars Atmosphere\n\n");

    if (scanf("%d", &sdin) != 1 || sdin < 1 || sdin > 4)
        return 1;

    switch (sdin) {
        case 1: 
            gas_density = 1.204;
            gas_dynamic_viscosity = 0.0000181;
            break;
        case 2: 
            gas_density = 0.166;
            gas_dynamic_viscosity = 0.0000196;
            break;
        case 3: 
            gas_density = 1.842;
            gas_dynamic_viscosity = 0.0000147;
            break;
        case 4: 
            gas_density = 0.020;
            gas_dynamic_viscosity = 0.0000110;
            break;
    }
    
}else if (sdin == 2) {
    printf("\n--- Manual Ball Specifications ---\n");

    printf("Mass (kg, e.g. 0.145): ");
    if (scanf("%lf", &ball.m) != 1 || ball.m <= 0.0) return 1;

    printf("Radius (m, e.g. 0.0366): ");
    if (scanf("%lf", &ball.r) != 1 || ball.r <= 0.0) return 1;

    printf("Base Drag Coefficient d_c (e.g. 0.35): ");
    if (scanf("%lf", &ball.d_c) != 1 || ball.d_c < 0.0) return 1;

    printf("Low-Speed Drag Coefficient d_c_low (e.g. 0.50): ");
    if (scanf("%lf", &ball.d_c_low) != 1 || ball.d_c_low < 0.0) return 1;

    printf("High-Speed Drag Coefficient d_c_high (e.g. 0.28): ");
    if (scanf("%lf", &ball.d_c_high) != 1 || ball.d_c_high < 0.0) return 1;

    printf("Critical Reynolds Number (e.g. 160000): ");
    if (scanf("%lf", &ball.critical_Reynolds_number) != 1 || ball.critical_Reynolds_number <= 0.0) return 1;

    printf("Asymmetry Coefficient (e.g. 0.002): ");
    if (scanf("%lf", &ball.asymn_c) != 1) return 1;

    printf("Restitution Coefficient e (0.0 to 1.0, e.g. 0.52): ");
    if (scanf("%lf", &ball.e) != 1 || ball.e < 0.0 || ball.e > 1.0) return 1;

    printf("Sliding Friction Coefficient mu (e.g. 0.45): ");
    if (scanf("%lf", &ball.mu) != 1 || ball.mu < 0.0) return 1;

    printf("Gravity force m/(s*s)(e.g. 9.81): ");
    if (scanf("%lf", &G) != 1 || G < 0.0) return 1;

    printf("Gas density kg/(m*m*m) (e.g. 1.225): ");
    if (scanf("%lf", &gas_density) != 1 || gas_density < 0.0) return 1;

    printf("Gas dynamic viscosity Pa*s (e.g. 0.0000181): ");
    if (scanf("%lf", &gas_dynamic_viscosity) != 1 || gas_dynamic_viscosity < 0.0) return 1;
}
    V wind ;
    printf("\n\n--- THROW Specifications ---\n\n");

    printf("Start high m (e.g. 1.5): ");
    if (scanf("%lf", &ball.y) != 1) return 1;
    printf("Throwing force N (e.g. 5): ");
    if (scanf("%lf", &throwing_force) != 1) return 1;
    printf("Throwing angle rad(e.g. 3.1415 or -1.5): ");
    if (scanf("%lf", &angle) != 1) return 1;
    printf("Force application time s (e.g. 0.08): ");
    if (scanf("%lf", &force_application_time) != 1) return 1;
    printf("Start rotation rad/sec (e.g. 50 or -50): ");
    if (scanf("%lf", &ball.sp) != 1) return 1;
    printf("Gas vertical velocity m/s (e.g. 5 or -5 (+ -> up , - -> down)): ");
    if (scanf("%lf", &(wind.v)) != 1) return 1;
    printf("Gas horizontal velocity m/s (e.g. 5 or -5 (+ -> right , - -> left)): ");
    if (scanf("%lf", &(wind.h)) != 1) return 1;

    printf("\nAccuracy (calculating every Xs, e.g. 0.001): ");
    if (scanf("%lf", &dt) != 1) return 1;
    putchar('\n');
    ball.A = ball.r * ball.r * PI ;

    db scale ;
    printf("\nGraph scale (e.g 2): ");
    if (scanf("%lf", &scale) != 1) return 1;
  
    while (ball.y != ball.r || fabs(ball.v) > 0.1){
            calc(&ball, wind, throwing_force, angle, force_application_time , gas_density , gas_dynamic_viscosity, G, &time, dt);
            if (temp % 300000 == 100000) {
            system("cls");
            printf("Working.\ncalculated %lld times", temp);
        } else if (temp % 300000 == 200000) {
        system("cls");
        printf("Working..\ncalculated %lld times", temp);
        } else if (temp % 300000 == 0) {
        system("cls");
        printf("Working...\ncalculated %lld times", temp);
        }
        process(ball, time, 0, temp, 1) ;
            if(temp>10000000000 && ball.y > 1000){ puts("Error 1");break;}

            temp++ ;
        }process(ball, time, 1, temp, scale) ;

    return 0 ;
}
