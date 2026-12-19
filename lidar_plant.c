#include <time.h>
#include <unistd.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include "lidar_plant.h"

struct scanner_signals_str scanner_signals_str;		


/* requested speed of the scanner head: 1 = slow, 2 = medium, 3 = fast, 0 = random (set by plant_init) */
static unsigned int requested_speed = 0;

/* Simulated time per plant activation. The plant counts its own activations and never
 * looks at the real clock. TIME_SCALE sets how fast the simulation runs compared to real time:
 *   1.0 = real time, 0.5 = slow motion (half speed), 2.0 = twice as fast
 * (it moves the person and the referee's clock; the head always turns one step per tick) */
#define TIME_SCALE        1.0
#define SIMULATED_TICK_S  (TICK_PERIOD_MS / 1e3 * TIME_SCALE)

#define ROOM_LEFT     -350.0
#define ROOM_RIGHT     400.0
#define ROOM_BOTTOM   -250.0
#define ROOM_TOP       300.0
#define PILLAR_X       250.0
#define PILLAR_Y       150.0
#define PILLAR_RADIUS   40.0

#define PERSON_RADIUS      25.0
#define WALK_SPEED_CM_S    80.0

struct waypoint {
	double x, y;		/* [cm] */
	double pause_s;		/* how long the person stays there */
};

static const struct waypoint route[] = {
	{ -200, -140, 4.0 },	/* waiting on the open floor */
	{  -70,   40, 0.0 },	/* cuts through the danger zone */
	{ -230,  160, 1.0 },
	{   40,  210, 1.0 },
	{  320,  -20, 1.0 },
	{   90,  -50, 6.0 },	/* works next to the robot, inside the danger zone */
	{  230, -180, 1.0 },	/* then walks back to the start */
};
#define N_WAYPOINTS  (sizeof(route) / sizeof(route[0]))

struct referee_str {
	int true_scan_current[N_SLITS];	
	int true_scan_previous[N_SLITS];	
	unsigned int scans_checked;
	unsigned int last_accuracy_pct;
	unsigned long int accuracy_sum_pct;
	unsigned int head_step;				
	bool person_in_danger_zone;					
	double person_x, person_y;				
	unsigned int intrusions;				
	unsigned int violations;			
	SemaphoreHandle_t lock;
};
static struct referee_str referee;

static double walk_time(unsigned int i)
{
	const struct waypoint *from = &route[i];
	const struct waypoint *to   = &route[(i + 1) % N_WAYPOINTS];
	return hypot(to->x - from->x, to->y - from->y) / WALK_SPEED_CM_S;
}

static void person_position(double t_sec, double *x, double *y)
{
	unsigned int i;
	double cycle = 0;
	double t, fraction;

	for (i = 0; i < N_WAYPOINTS; i++)
		cycle += route[i].pause_s + walk_time(i);
	t = fmod(t_sec, cycle);

	for (i = 0; i < N_WAYPOINTS; i++) {
		const struct waypoint *from = &route[i];
		const struct waypoint *to   = &route[(i + 1) % N_WAYPOINTS];

		if (t < from->pause_s) {				
			*x = from->x;
			*y = from->y;
			return;
		}
		t -= from->pause_s;

		if (t < walk_time(i)) {			
			fraction = t / walk_time(i);
			*x = from->x + (to->x - from->x) * fraction;
			*y = from->y + (to->y - from->y) * fraction;
			return;
		}
		t -= walk_time(i);
	}

	*x = route[0].x;
	*y = route[0].y;
}

bool find_nearest(const int *scan_str, int *nearest_cm, int *nearest_deg)
{
	unsigned int step;
	bool found = false;

	for (step = 0; step < N_SLITS; step++) {
		if (scan_str[step] == NO_READING)
			continue;
		if (!found || scan_str[step] < *nearest_cm) {
			*nearest_cm  = scan_str[step];
			*nearest_deg = step * DEG_PER_STEP;
			found = true;
		}
	}
	return found;
}

static bool person_is_in_danger_zone(double t_sec)
{
	double x, y;
	person_position(t_sec, &x, &y);
	double distance_to_body = sqrt(x * x + y * y) - PERSON_RADIUS;
	return distance_to_body < DANGER_ZONE_CM;
}

static double distance_to_walls(double dir_x, double dir_y)
{
	double nearest = 1e9;
	if (dir_x > 0) nearest = fmin(nearest, ROOM_RIGHT  / dir_x);
	if (dir_x < 0) nearest = fmin(nearest, ROOM_LEFT   / dir_x);
	if (dir_y > 0) nearest = fmin(nearest, ROOM_TOP    / dir_y);
	if (dir_y < 0) nearest = fmin(nearest, ROOM_BOTTOM / dir_y);
	return nearest;
}

static double distance_to_circle(double dir_x, double dir_y,
                                 double centre_x, double centre_y, double radius)
{
	double along_ray = dir_x * centre_x + dir_y * centre_y;
	double miss_sq   = centre_x * centre_x + centre_y * centre_y - along_ray * along_ray;

	if (along_ray <= 0 || miss_sq > radius * radius)
		return 1e9;
	return along_ray - sqrt(radius * radius - miss_sq);
}

static unsigned int laser_measure(unsigned int step, double t_sec)
{
	double angle_rad = step * DEG_PER_STEP * M_PI / 180.0;
	double dir_x = sin(angle_rad);
	double dir_y = cos(angle_rad);
	double person_x, person_y;
	person_position(t_sec, &person_x, &person_y);

	double d = distance_to_walls(dir_x, dir_y);
	d = fmin(d, distance_to_circle(dir_x, dir_y, PILLAR_X, PILLAR_Y, PILLAR_RADIUS));
	d = fmin(d, distance_to_circle(dir_x, dir_y, person_x, person_y, PERSON_RADIUS));
	return (unsigned int)lround(d);
}

void referee_check_scan(const int *scan_str)
{
	unsigned int step;
	unsigned int correct = 0;

	xSemaphoreTake(referee.lock, portMAX_DELAY);
	for (step = 0; step < N_SLITS; step++) {
		if (scan_str[step] == referee.true_scan_previous[step])
			correct++;
	}
	if (referee.scans_checked > 0) {
		referee.last_accuracy_pct = correct * 100 / N_SLITS;
		referee.accuracy_sum_pct += referee.last_accuracy_pct;
	}
	referee.scans_checked++;
	xSemaphoreGive(referee.lock);
}

void plant_init(unsigned int speed)
{
	referee.lock = xSemaphoreCreateMutex();
	configASSERT(referee.lock != NULL);

	if (speed == 0) {
		srand(time(NULL));
		speed = (rand() % 3) + 1;
	}
	requested_speed = speed;
	safety_output_str.nearest_angle_deg = -1;	/* nothing seen yet */

	scan_memory_str.buffer[0].scan_number = 0;
	scan_memory_str.buffer[1].scan_number = 0;
	scan_memory_str.filling = &scan_memory_str.buffer[0];
	scan_memory_str.ready   = &scan_memory_str.buffer[1];

	for (int i = 0; i < N_SLITS; i++) {
		scan_memory_str.buffer[0].distance_cm[i] = NO_READING;
		scan_memory_str.buffer[1].distance_cm[i] = NO_READING;
	}

}


#define VIEWER_PORT   5005		/* UDP port of lidar_viewer.py */
#define STATUS_EVERY  4			/* status line every 4 activations = 5 times a second */

void scope(void* parameter){
	struct periodic_thread *th = (struct periodic_thread *) parameter;
	TickType_t xLastWakeTime = xTaskGetTickCount();

	static int scan_str[N_SLITS];
	static char packet[4096];
	struct safety_output_str safety;		
	struct referee_str score;			
	unsigned int step, scan_number, scored, average, rpm, missing;
	unsigned int activation = 0;
	int len;
	char nearest[32];

	/* UDP socket towards the viewer, on this computer (127.0.0.1) */
	int sock = socket(AF_INET, SOCK_DGRAM, 0);
	struct sockaddr_in viewer;
	memset(&viewer, 0, sizeof(viewer));
	viewer.sin_family      = AF_INET;
	viewer.sin_port        = htons(VIEWER_PORT);
	viewer.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

	while (1) {
		xTaskDelayUntil(&xLastWakeTime, th->period);

		xSemaphoreTake(scan_memory_str.lock, portMAX_DELAY);
		memcpy(scan_str, scan_memory_str.ready->distance_cm, sizeof(scan_str));
		scan_number = scan_memory_str.ready->scan_number;
		xSemaphoreGive(scan_memory_str.lock);

		xSemaphoreTake(safety_output_str.lock, portMAX_DELAY);
		safety = safety_output_str;
		xSemaphoreGive(safety_output_str.lock);

		xSemaphoreTake(referee.lock, portMAX_DELAY);
		score = referee;
		xSemaphoreGive(referee.lock);

		missing = 0;
		for (step = 0; step < N_SLITS; step++) {
			if (scan_str[step] == NO_READING)
				missing++;
		}
		scored  = (score.scans_checked > 0) ? score.scans_checked - 1 : 0;
		average = (scored > 0) ? score.accuracy_sum_pct / scored : 0;
		rpm     = (safety.rotation_period_ns > 0) ? 60.0 * NSEC_PER_SEC / safety.rotation_period_ns : 0;

		len = snprintf(packet, sizeof(packet),
		               "LIDAR n_slits=%d deg_per_step=%d danger_zone_cm=%d head_step=%u beam_cm=%d "
		               "scan_number=%u rpm=%u nearest_cm=%d nearest_deg=%d stop=%d stop_reason=%d "
		               "in_danger_zone=%d intrusions=%u violations=%u acc_last=%u acc_avg=%u scored=%u "
		               "missing=%u person_x=%ld person_y=%ld person_r=%d "
		               "room_left=%d room_right=%d room_bottom=%d room_top=%d pillar_x=%d pillar_y=%d pillar_r=%d scan=",
		               N_SLITS, DEG_PER_STEP, DANGER_ZONE_CM,
		               score.head_step, score.true_scan_current[score.head_step],
		               scan_number, rpm, safety.nearest_distance_cm, safety.nearest_angle_deg,
		               safety.stop_robot, (int) safety.reason, score.person_in_danger_zone, score.intrusions, score.violations,
		               score.last_accuracy_pct, average, scored, missing,
		               lround(score.person_x), lround(score.person_y), (int) PERSON_RADIUS,
		               (int) ROOM_LEFT, (int) ROOM_RIGHT, (int) ROOM_BOTTOM, (int) ROOM_TOP,
		               (int) PILLAR_X, (int) PILLAR_Y, (int) PILLAR_RADIUS);
		for (step = 0; step < N_SLITS; step++)
			len += snprintf(packet + len, sizeof(packet) - len, (step == 0) ? "%d" : ",%d", scan_str[step]);
		if (sock >= 0)
			sendto(sock, packet, len, 0, (struct sockaddr *) &viewer, sizeof(viewer));

		if (activation % STATUS_EVERY == 0) {
			if (safety.nearest_angle_deg >= 0)
				snprintf(nearest, sizeof(nearest), "%4d cm at %3d deg", safety.nearest_distance_cm, safety.nearest_angle_deg);
			else
				snprintf(nearest, sizeof(nearest), "%-17s", "-");
			printf("\rscan %-5u %3u RPM | nearest %s | robot %-7s | map %3u%% | missing %3u | violations %u ",
			       scan_number, rpm, nearest, safety.stop_robot ? "STOPPED" : "running",
			       average, missing, score.violations);
			fflush(stdout);
		}
		activation++;
	}
}

void lidar(void* parameter){
	printf("LiDAR Start\n");

	xSemaphoreTake(scanner_signals_str.lock, portMAX_DELAY);
	scanner_signals_str.slit = 0;
	scanner_signals_str.home_slit = 0;
	scanner_signals_str.distance_cm = 0;
	xSemaphoreGive(scanner_signals_str.lock);

	unsigned int tick = 0;
	unsigned int step = N_SLITS - 1;		
	unsigned int previous_slit;
	int distance_cm = 0;
	bool new_step;
	bool robot_stopped;
	bool person_inside;
	double t_sec;

	/* Speed of the head: the slit stays 0 (or 1) for 3, 2 or 1 activations
	 *   speed 1 = slow   -> one revolution every 1080 activations
	 *   speed 2 = medium -> one revolution every  720 activations
	 *   speed 3 = fast   -> one revolution every  360 activations
	 * (with TICK_PERIOD_MS 5: 5.4 s, 3.6 s, 1.8 s = 11, 17, 33 RPM) */
	unsigned int speed = requested_speed;
	unsigned int ticks_per_half_step = 4 - speed;

	unsigned int max_reaction_ticks   = (unsigned int) lround(MAX_REACTION_S / SIMULATED_TICK_S);
	unsigned int ticks_in_danger_zone = 0;
	bool violation_counted = false;

	struct periodic_thread *th = (struct periodic_thread *) parameter;
	TickType_t xLastWakeTime = xTaskGetTickCount();

	while (1) {
		xTaskDelayUntil(&xLastWakeTime, th->period);
		t_sec = tick * SIMULATED_TICK_S;			/* simulated time */

		xSemaphoreTake(scanner_signals_str.lock, portMAX_DELAY);

		previous_slit = scanner_signals_str.slit;
		if (tick % ticks_per_half_step == 0) {
			if (scanner_signals_str.slit == 0)
				scanner_signals_str.slit = 1;
			else
				scanner_signals_str.slit = 0;
		}

		new_step = (previous_slit == 0 && scanner_signals_str.slit == 1);
		if (new_step) {
			step = (step + 1) % N_SLITS;
			distance_cm = laser_measure(step, t_sec);
			scanner_signals_str.distance_cm = distance_cm;
		}

		if (step == 0)
			scanner_signals_str.home_slit = scanner_signals_str.slit;
		else
			scanner_signals_str.home_slit = 0;

		if (new_step) {
			xSemaphoreTake(referee.lock, portMAX_DELAY);
			if (step == 0)
				memcpy(referee.true_scan_previous, referee.true_scan_current,
				       sizeof(referee.true_scan_current));
			referee.true_scan_current[step] = distance_cm;
			referee.head_step = step;
			xSemaphoreGive(referee.lock);
		}

		xSemaphoreGive(scanner_signals_str.lock);

		xSemaphoreTake(safety_output_str.lock, portMAX_DELAY);
		robot_stopped = safety_output_str.stop_robot;
		xSemaphoreGive(safety_output_str.lock);

		person_inside = person_is_in_danger_zone(t_sec);

		xSemaphoreTake(referee.lock, portMAX_DELAY);

		if (person_inside) {
			if (ticks_in_danger_zone == 0) {			
				referee.intrusions++;
				violation_counted = false;
			}
			ticks_in_danger_zone++;
			if (ticks_in_danger_zone > max_reaction_ticks && !robot_stopped && !violation_counted) {
				referee.violations++;
				violation_counted = true;
			}
		}
		else {
			ticks_in_danger_zone = 0;
		}
		referee.person_in_danger_zone = person_inside;
		person_position(t_sec, &referee.person_x, &referee.person_y);

		xSemaphoreGive(referee.lock);

		tick++;
	}
}
