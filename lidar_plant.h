#ifndef LIDAR_PLANT_H
#define LIDAR_PLANT_H

#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

/*
* Simulation tick period 
* TODO: adjust the simulation tick period as needed for the plant simulation
*/
#define TICK_PERIOD_MS   3 //Il nostro interesse è avere il valore più basso possibile tale che il periodo dei task acquisition e home sia pari ad almeno 1 tick (ovvero 1 ms essendo il tickrate nel config di freertos pari a 1khz)
#define TICK_PERIOD      pdMS_TO_TICKS(TICK_PERIOD_MS)

/*
 * Scanner specifications
 */
#define N_SLITS       180				// slits on the code wheel = angular steps per revolution
#define DEG_PER_STEP  (360 / N_SLITS)	// 2 degrees per step (one step = one slit)
#define NO_READING    -1				// value left in the scan_str for a failed capture
#define DANGER_ZONE_CM  100				// person closer than this to the scanner -> robot arm must stop
#define MAX_REACTION_S  2.0				// maximum allowed reaction time for the robot arm after a person enters the danger zone
/*
 * Time conversion constants
 */
#define NSEC_PER_SEC  1000000000ULL
#define NSEC_PER_TICK (NSEC_PER_SEC / configTICK_RATE_HZ)

/*
 * Periodic thread descriptor
 */
struct periodic_thread {
	int index;
	TickType_t period;
	UBaseType_t priority;
};

struct scanner_signals_str {
	unsigned int slit;
	unsigned int home_slit;
	int distance_cm;
	// TODO: add a mutex to protect access to the scanner signals
	SemaphoreHandle_t lock;
};
extern struct scanner_signals_str scanner_signals_str;

/*
 * Scan buffer
 */
struct scan_str {
	int distance_cm[N_SLITS];	// distance at each step [cm], NO_READING if missed
	unsigned int scan_number;	// 1, 2, 3, ..., tells readers "this is a new scan_str"
};

/*
 * Scans Memory
 */
struct scan_memory_str {
	struct scan_str buffer[2];		// the two scans buffers
	struct scan_str *filling;		// the scan_str currently in progress
	struct scan_str *ready;			// the most recently completed scan_str
	// TODO: add a mutex to protect access to the scan memory
	SemaphoreHandle_t lock; //lo chiamo lock perché viene richiamato anche in lidar_plant.c come lock, quindi per coerenza lo chiamo lock anche qui
};
extern struct scan_memory_str scan_memory_str;

/*
 * Safety output
 */

enum stop_reason {
	STOP_NONE,
	STOP_DANGER_ZONE,
	STOP_INVALID_SCAN
};

struct safety_output_str {
	unsigned long int rotation_period_ns;	// time for one revolution of the head
	int nearest_distance_cm;				// nearest object in the last scan_str [cm]
	int nearest_angle_deg;					// direction of the nearest object in the last scan_str [deg]
	bool stop_robot;						// true = robot arm must stop
	enum stop_reason reason;				// reason for stopping the robot arm
	// TODO: add a mutex to protect access to the safety output
	SemaphoreHandle_t lock; //stesso discorso di prima
};
extern struct safety_output_str safety_output_str;

/*
 * Simulation functions
 */
void referee_check_scan(const int *scan_str); 	// it compares your scan_str with the ideal scan_str
void lidar(void* parameter);					// simulation: head, encoder, laser, room, person, robot arm
void scope(void* parameter);					// status line + data for the map viewer
void plant_init(unsigned int speed); 			// plant initialization

/*
 * Utility functions
 */
bool find_nearest(const int *scan_str, int *nearest_cm, int *nearest_deg); 		// finds the nearest detected object in the scan_str

#endif
