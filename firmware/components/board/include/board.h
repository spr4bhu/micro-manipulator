/* Every pin and every motor/supply value lives here. */
#ifndef BOARD_H
#define BOARD_H

#define BOARD_AXES            3

/* motor drivers: 3x TB6612, PWMA/PWMB tied to 3V3 */
#define BOARD_STBY_GPIO       10              /* shared, low = all motors off */
/*                             AIN1 AIN2 BIN1 BIN2 */
#define BOARD_M1_PINS         { 14,  13,  12,  11 }
#define BOARD_M2_PINS         { 16,  15,   7,   6 }
#define BOARD_M3_PINS         {  5,   4,   2,   1 }

/* encoders: 3x AS5600, one pair of wires each */
#define BOARD_ENC_SDA         {  8, 17, 39 }
#define BOARD_ENC_SCL         {  9, 18, 40 }

#define BOARD_BOOT_GPIO       0

/* motor JK42HS34-0316 */
#define MOTOR_POLE_PAIRS      50
#define MOTOR_R_COIL_OHM      81.0f           /* measured 80.6-82.5 */
#define MOTOR_SUPPLY_V        9.0f            /* the adapter; too low a number here means too much current */
#define MOTOR_MAX_CURRENT_A   0.08f           /* peak per coil, no current sensing */

/* All motors off. Call first in app_main. */
void board_init(void);

#endif
