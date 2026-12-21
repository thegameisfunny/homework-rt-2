#include <poll.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

#include "lidar_plant.h"

#define KEYBOARD_PRIORITY       ( tskIDLE_PRIORITY + 1 )

#define TASK_STACK_SIZE         ( configMINIMAL_STACK_SIZE * 4 )

/*
 * Shared data
 */
struct scan_memory_str scan_memory_str;
struct safety_output_str safety_output_str;


/***************************** Tasks ********************************/

/*
 * Acquisition Task
 * A) Sample the scanner signals at each activation period.
 * B) Detect rising edges on the slit signal.
 * C) Detect the home slit and complete the scan.
 * D) Swap buffers and check scan accuracy
 */
static void acquisition_task(void* parameter){

	struct periodic_thread *th = (struct periodic_thread *) parameter;

	// TODO: Handle periodic activation
	TickType_t xLastWakeTime;
	const TickType_t xBlockTime = th->period;
	xLastWakeTime = xTaskGetTickCount();

	unsigned int step = 0;			// current angular step within the scan_str (i.e., 0 to N_SLITS-1)
	bool synchronised = false;		// true after the first home slit has been seen
	unsigned int last_slit = 0;		// previous slit state, either 0 or 1
	unsigned int slit, home_slit;	// current slit and home slit state (e.g., home_slit = 1 if the home slit is detected)
	int distance_cm;				// current distance reading in cm

	bool rising_edge;				// true if a rising edge is detected on the slit signal (last_slit == 0 && slit == 1)
	struct scan_str *completed;		// pointer to the most recently completed scan_str

	while (1) {

		vTaskDelayUntil(&xLastWakeTime, xBlockTime);

		// 1. Sampling
		// TODO: sample the scanner signals (scanner_signals_str)
		xSemaphoreTake(scanner_signals_str.lock, portMAX_DELAY);
		slit = scanner_signals_str.slit;
		home_slit = scanner_signals_str.home_slit;
		distance_cm = scanner_signals_str.distance_cm;
		xSemaphoreGive(scanner_signals_str.lock);


		// 2. Rising edge detection
		// TODO: detect a rising edge on the slit signal and continue only if one is found
		rising_edge = (last_slit == 0 && slit == 1);
		last_slit = slit;
		if (!rising_edge) {
			continue;
		}

		// 3. Home slit detection
		// If we detect the home slit rising edge we are back at angle 0, so the scan we were filling is complete
		// NOTE: the condition home_slit == 1 is sufficient as we already detected the rising edge in step 2, hence
		//		 we only need to make sure that it was the home slit one
		if (home_slit == 1) {

			// If we have already seen the first home slit, the current scan_str is complete
			if (synchronised) {

				// a. Swap the buffers
				// TODO: swap the filling buffer with the ready buffer (scan_memory_str)
				xSemaphoreTake(scan_memory_str.lock, portMAX_DELAY);
				scan_memory_str.filling->scan_number = scan_memory_str.ready->scan_number + 1;
				completed = scan_memory_str.filling;
				scan_memory_str.filling = scan_memory_str.ready;
				scan_memory_str.ready = completed;
				xSemaphoreGive(scan_memory_str.lock);

				// b. Safety check
				// Compute the accuracy of the completed scan
				referee_check_scan(completed->distance_cm);

				// c. Clear the filling buffer
				// TODO: the filling buffer must be reinitialized with NO_READING
				for (int i = 0; i < N_SLITS; i++) {
					scan_memory_str.filling->distance_cm[i] = NO_READING;
				}

			}

			// Mark that we have seen the home slit at least once
			synchronised = true;
			step = 0;
		}

		// 4. Store the current sample
		// TODO: store the current distance reading in the filling buffer (scan_memory_str)
		if (synchronised && step < N_SLITS) {
			scan_memory_str.filling->distance_cm[step] = distance_cm;
		}//Non è necessario proteggere filling con un mutex poiché solo questo task scrive in filling, mentre gli altri task leggono solo da ready
		step++;
	}
}

/*
 * Safety task
 * A) measures the rotation period from the home pulse
 * B) on every new complete scan, it finds the nearest object and stops the robot if it is
 *    inside the danger zone or if the scan is not valid (some samples missing)
 */
static void safety_task(void* parameter){

	struct periodic_thread *th = (struct periodic_thread *) parameter;

	// TODO: Handle periodic activation
	TickType_t xLastWakeTime;
	const TickType_t xBlockTime = th->period;
	xLastWakeTime = xTaskGetTickCount();

	TickType_t time_home = 0;        	// time of the current home slit detection
	TickType_t last_time_home = 0;   	// time of the previous home slit detection
	bool first_home = true;  			// flag to indicate if this is the first home slit detection
	unsigned int last_home_slit = 0;	// previous state of the home slit
	unsigned int home_slit;				// current state of the home slit

	unsigned int last_scan_seen = 0;	// number of the last scan_str seen
	bool new_scan;						// flag indicating if a new scan_str is available
	bool invalid = false;				// flag indicating if a scan_str is invalid
	int nearest_cm = 0;					// distance to the nearest object in cm
	int nearest_deg = -1;				// angle to the nearest object in degrees

	while (1) {

		vTaskDelayUntil(&xLastWakeTime, xBlockTime);

		// 1. Rotation period (time between two rising edges of home_slit)
		// TODO 1: sample the home slit  
		xSemaphoreTake(scanner_signals_str.lock, portMAX_DELAY);
		home_slit = scanner_signals_str.home_slit;
		xSemaphoreGive(scanner_signals_str.lock);
		// TODO 2: detect the home slit rising edge
		if(last_home_slit == 0 && home_slit == 1) {
			
		// TODO 3: compute the rotation period between two home slits
		// NOTE: the macro NSEC_PER_TICK is already available
		// SUGGESTION: use xTaskGetTickCount()

			time_home = xTaskGetTickCount();
			if (!first_home) {
				xSemaphoreTake(safety_output_str.lock, portMAX_DELAY);
				safety_output_str.rotation_period_ns = (time_home - last_time_home) * NSEC_PER_TICK;
				xSemaphoreGive(safety_output_str.lock);
			}
			last_time_home = time_home;
			first_home = false;
		}
		last_home_slit = home_slit;

		

		// 2. Safety: find the nearest detected object in the current scan
		// TODO: handle concurrency on the scan_memory_str struct
		xSemaphoreTake(scan_memory_str.lock, portMAX_DELAY);
		new_scan = (scan_memory_str.ready->scan_number != last_scan_seen);
		if (new_scan) {
			last_scan_seen = scan_memory_str.ready->scan_number;
			invalid = (scan_memory_str.ready->distance_cm[N_SLITS - 1] == NO_READING);
			if(!invalid)
				find_nearest(scan_memory_str.ready->distance_cm, &nearest_cm, &nearest_deg);

		}
		xSemaphoreGive(scan_memory_str.lock);

		if (!new_scan)
			continue;

		// 3. Update safety output
		// TODO: handle concurrency on the safety_output_str struct
		xSemaphoreTake(safety_output_str.lock, portMAX_DELAY);
		// TODO: complete the else branch
		if (invalid) {
			safety_output_str.nearest_distance_cm = -1;
			safety_output_str.nearest_angle_deg   = -1;
			safety_output_str.stop_robot = true;
			safety_output_str.reason = STOP_INVALID_SCAN;
		} else {
			// TODO: update the safety output with the nearest object information
			safety_output_str.nearest_distance_cm = nearest_cm;
			safety_output_str.nearest_angle_deg = nearest_deg;
			// TODO: set the stop_robot flag based on the danger zone condition
			// NOTE: the robotic arm should stop if an object is within the danger zone
			if (nearest_cm < DANGER_ZONE_CM) {
				safety_output_str.reason = STOP_DANGER_ZONE;
				safety_output_str.stop_robot = true;
			} else {
				safety_output_str.reason = STOP_NONE;
				safety_output_str.stop_robot = false;
			}
		}
		xSemaphoreGive(safety_output_str.lock);
	}
}

static void keyboard_task(void* parameter){

	struct periodic_thread *th = (struct periodic_thread *) parameter;
	TickType_t xLastWakeTime = xTaskGetTickCount();

	struct pollfd pfd = { .fd = STDIN_FILENO, .events = POLLIN };
	char buf[64];
	ssize_t n;

	while (1) {
		xTaskDelayUntil(&xLastWakeTime, th->period);

		if (poll(&pfd, 1, 0) <= 0 || !(pfd.revents & (POLLIN | POLLHUP)))
			continue;

		n = read(STDIN_FILENO, buf, sizeof(buf));
		if (n == 0)
			pfd.fd = -1;
		for (ssize_t i = 0; i < n; i++) {
			if (buf[i] == 'q')
				vTaskEndScheduler();
		}
	}
}


int main(int argc, char *argv[]){

	/* Speed from the command line:  ./lidar [1|2|3]  */
	int speed = 0;
	if (argc > 1) {
		speed = atoi(argv[1]);
		if (speed < 1 || speed > 3) {
			fprintf(stderr, "Usage: %s [speed]\n"
			                "   speed 1 = slow, 2 = medium, 3 = fast\n"
			                "   no speed = random\n", argv[0]);
			return 1;
		}
	}

	printf("LiDAR running. q + Enter to quit.  Map: run  python3 lidar_viewer.py  in another terminal\n");

	// TODO: initialize the required structures for the acquisition and safety threads
	static struct periodic_thread th_lidar;
	static struct periodic_thread th_buddy;
	static struct periodic_thread th_keyboard;
	static struct periodic_thread th_acquisition;
	static struct periodic_thread th_safety;

	// TODO: initialize the mutexes for the shared structures
	scan_memory_str.lock = xSemaphoreCreateMutex();
	safety_output_str.lock = xSemaphoreCreateMutex();
	scanner_signals_str.lock = xSemaphoreCreateMutex();

	// Plant initialization
	plant_init(speed);

	// Simulation thread
	th_lidar.index = 1;
	th_lidar.period = TICK_PERIOD;

	// TODO: set the priority for the lidar thread
	th_lidar.priority = tskIDLE_PRIORITY + 2; //PRIORITÀ PIÙ BASSA TRA I TASK RT

	if (xTaskCreate(lidar, "lidar", TASK_STACK_SIZE, &th_lidar, th_lidar.priority, NULL) != pdPASS) {
		fprintf(stderr, "Cannot create tasks\n");
		return 1;
	}

	// Acquisition thread
	// TODO: configure and create the acquisition thread
	th_acquisition.index = 2;
	th_acquisition.period = TICK_PERIOD/3; //Facciamo in modo che a velocità massima ci siano almeno 3 campioni di slit e home slit, così da avere una lettura accurata dei fronti di salita non soggetta a ritardi
	th_acquisition.priority = tskIDLE_PRIORITY + 3;

	if (xTaskCreate(acquisition_task, "acquisition", TASK_STACK_SIZE, &th_acquisition, th_acquisition.priority, NULL) != pdPASS) {
		fprintf(stderr, "Cannot create tasks\n");
		return 1;
	}

	// Safety thread 
	// TODO: configure and create the safety thread
	th_safety.index = 3;
	th_safety.period = TICK_PERIOD/3; //Stesso periodo di Acquisition
	th_safety.priority = tskIDLE_PRIORITY + 3; //Stessa priorità di acquisition 

	if (xTaskCreate(safety_task, "safety", TASK_STACK_SIZE, &th_safety, th_safety.priority, NULL) != pdPASS) {
		fprintf(stderr, "Cannot create tasks\n");
		return 1;
	}

	// Scope thread 
	// TODO: configure and create the scope thread (buddy thread)
	// NOTE: the scope thread does not require real-time scheduling
	// INFO: the buddy thread runs the "scope" function already implemented in the lidar_plant.c source
	th_buddy.index = 4;
	th_buddy.period = pdMS_TO_TICKS(100);
	th_buddy.priority = tskIDLE_PRIORITY + 1;

	if (xTaskCreate(scope, "buddy", TASK_STACK_SIZE, &th_buddy, th_buddy.priority, NULL) != pdPASS) {
		fprintf(stderr, "Cannot create tasks\n");
		return 1;
	}

	th_keyboard.index = 5;
	th_keyboard.period = pdMS_TO_TICKS(100);
	th_keyboard.priority = KEYBOARD_PRIORITY;

	if (xTaskCreate(keyboard_task, "keyboard", TASK_STACK_SIZE, &th_keyboard, th_keyboard.priority, NULL) != pdPASS) {
		fprintf(stderr, "Cannot create tasks\n");
		return 1;
	}

	vTaskStartScheduler();

  	printf("\nEXIT!\n");

	return 0;
}
