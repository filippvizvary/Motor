#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/pwm.h"

#define ESC_GPIO 0
#define PWM_FREQ_HZ 50
#define MIN_PULSE_US 1000
#define MAX_PULSE_US 2000
#define DEFAULT_SPIN_MIN_US 1120
#define SLEW_TICK_US 20000
#define DEFAULT_ACCEL_STEP_US 3
#define DEFAULT_DECEL_STEP_US 5
#define DEFAULT_MAX_US 1700

static uint esc_wrap;
static float esc_clkdiv;
static uint16_t current_pulse_us = MIN_PULSE_US;
static uint16_t target_pulse_us = MIN_PULSE_US;
static uint16_t spin_min_us = DEFAULT_SPIN_MIN_US;
static uint16_t max_us = DEFAULT_MAX_US;
static uint16_t accel_step_us = DEFAULT_ACCEL_STEP_US;
static uint16_t decel_step_us = DEFAULT_DECEL_STEP_US;
static bool calibrate_armed = false;
static bool esc_armed = false;
static bool esc_output_enabled = false;

static void esc_init(uint gpio)
{
	gpio_set_function(gpio, GPIO_FUNC_PWM);
	uint slice = pwm_gpio_to_slice_num(gpio);

	uint32_t sys_hz = clock_get_hz(clk_sys);
	uint32_t target_top = 20000 - 1;
	esc_clkdiv = (float)sys_hz / (PWM_FREQ_HZ * (target_top + 1));
	esc_wrap = target_top;

	pwm_set_clkdiv(slice, esc_clkdiv);
	pwm_set_wrap(slice, esc_wrap);
	pwm_set_enabled(slice, false);
}

static void esc_output_on(void)
{
	if (esc_output_enabled) return;

	gpio_set_function(ESC_GPIO, GPIO_FUNC_PWM);
	uint slice = pwm_gpio_to_slice_num(ESC_GPIO);
	pwm_set_enabled(slice, true);
	esc_output_enabled = true;
}

static void esc_output_off(void)
{
	if (!esc_output_enabled)
	{
		gpio_set_dir(ESC_GPIO, GPIO_IN);
		gpio_disable_pulls(ESC_GPIO);
		return;
	}

	uint slice = pwm_gpio_to_slice_num(ESC_GPIO);
	pwm_set_enabled(slice, false);
	gpio_set_dir(ESC_GPIO, GPIO_IN);
	gpio_disable_pulls(ESC_GPIO);
	esc_output_enabled = false;
}

static void esc_write_us(uint gpio, uint16_t pulse_us)
{
	if (pulse_us < MIN_PULSE_US) pulse_us = MIN_PULSE_US;
	if (pulse_us > MAX_PULSE_US) pulse_us = MAX_PULSE_US;
	if (!esc_output_enabled) return;

	uint slice = pwm_gpio_to_slice_num(gpio);
	uint chan = pwm_gpio_to_channel(gpio);

	uint16_t level = (uint16_t)((pulse_us * (esc_wrap + 1)) / 20000);
	pwm_set_chan_level(slice, chan, level);
	current_pulse_us = pulse_us;
}

static uint16_t percent_to_us(int percent)
{
	if (percent < 0) percent = 0;
	if (percent > 100) percent = 100;
	if (percent == 0) return MIN_PULSE_US;

	return (uint16_t)(spin_min_us + ((max_us - spin_min_us) * percent) / 100);
}

static void set_target_us(uint16_t pulse_us)
{
	if (pulse_us < MIN_PULSE_US) pulse_us = MIN_PULSE_US;
	if (pulse_us > max_us) pulse_us = max_us;
	target_pulse_us = pulse_us;
}

static void ramp_update(void)
{
	if (!esc_armed)
	{
		target_pulse_us = MIN_PULSE_US;
		if (current_pulse_us != MIN_PULSE_US)
		{
			esc_write_us(ESC_GPIO, MIN_PULSE_US);
		}
		return;
	}

	if (current_pulse_us == target_pulse_us) return;

	if (current_pulse_us < target_pulse_us)
	{
		uint16_t next = (uint16_t)(current_pulse_us + accel_step_us);
		if (next > target_pulse_us) next = target_pulse_us;
		esc_write_us(ESC_GPIO, next);
	}
	else
	{
		uint16_t next = (current_pulse_us > decel_step_us) ? (uint16_t)(current_pulse_us - decel_step_us) : MIN_PULSE_US;
		if (next < target_pulse_us) next = target_pulse_us;
		esc_write_us(ESC_GPIO, next);
	}
}

static void print_help(void)
{
	printf("Commands:\r\n");
	printf("  help          - show this help\r\n");
	printf("  arm           - send minimum throttle for 3 seconds\r\n");
	printf("  disarm        - force minimum throttle and lock controls\r\n");
	printf("  stop          - set minimum throttle\r\n");
	printf("  exit          - alias of stop\r\n");
	printf("  set <0-100>   - set throttle in percent\r\n");
	printf("  setus <1000-maxus> - set pulse width in microseconds\r\n");
	printf("  accel <1-30>  - acceleration step (us per 20ms tick)\r\n");
	printf("  decel <1-40>  - deceleration step (us per 20ms tick)\r\n");
	printf("  maxus <1300-2000> - throttle ceiling for safety\r\n");
	printf("  spinmin <1050-1400> - set minimum spinning pulse\r\n");
	printf("  calibrate_arm - arm calibration (does not change throttle)\r\n");
	printf("  calibrate_go  - run calibration (MAX 5s, then MIN 5s)\r\n");
	printf("  status        - print current pulse and percent\r\n");
}

static void print_status(void)
{
	int percent = (int)((100 * (current_pulse_us - MIN_PULSE_US)) / (MAX_PULSE_US - MIN_PULSE_US));
	printf("%s | Current: %u us (%d%%), target: %u us, spinmin: %u us, maxus: %u us, accel: %u, decel: %u\r\n",
		esc_armed ? "ARMED" : "DISARMED", current_pulse_us, percent, target_pulse_us, spin_min_us, max_us, accel_step_us, decel_step_us);
}

static void arm_esc(void)
{
	printf("Arming ESC at minimum throttle...\r\n");
	esc_output_on();
	esc_write_us(ESC_GPIO, MIN_PULSE_US);
	set_target_us(MIN_PULSE_US);
	sleep_ms(3000);
	esc_armed = true;
	printf("Arm sequence complete.\r\n");
}

static void disarm_esc(void)
{
	esc_armed = false;
	calibrate_armed = false;
	target_pulse_us = MIN_PULSE_US;
	esc_write_us(ESC_GPIO, MIN_PULSE_US);
	esc_output_off();
	printf("ESC disarmed. PWM signal is OFF until 'arm'.\r\n");
}

static void run_calibration(void)
{
	printf("CALIBRATION: remove propeller for safety.\r\n");
	esc_output_on();
	printf("Sending MAX throttle now. Connect ESC power in next 5 seconds...\r\n");
	esc_write_us(ESC_GPIO, MAX_PULSE_US);
	target_pulse_us = MAX_PULSE_US;
	sleep_ms(5000);

	printf("Sending MIN throttle for endpoint learn...\r\n");
	esc_write_us(ESC_GPIO, MIN_PULSE_US);
	target_pulse_us = MIN_PULSE_US;
	sleep_ms(5000);

	printf("Calibration sequence done. Run 'arm' then test with 'set'.\r\n");
}

static void handle_command(char *line)
{
	char *cmd = strtok(line, " \t\r\n");
	if (!cmd) return;
	for (size_t i = 0; cmd[i] != '\0'; i++)
	{
		cmd[i] = (char)tolower((unsigned char)cmd[i]);
	}

	if (strcmp(cmd, "help") == 0)
	{
		print_help();
		return;
	}

	if (strcmp(cmd, "arm") == 0)
	{
		arm_esc();
		print_status();
		return;
	}

	if (strcmp(cmd, "disarm") == 0)
	{
		disarm_esc();
		print_status();
		return;
	}

	if (strcmp(cmd, "stop") == 0)
	{
		set_target_us(MIN_PULSE_US);
		print_status();
		return;
	}

	if (strcmp(cmd, "exit") == 0)
	{
		set_target_us(MIN_PULSE_US);
		print_status();
		return;
	}

	if (strcmp(cmd, "status") == 0)
	{
		print_status();
		return;
	}

	if (strcmp(cmd, "set") == 0)
	{
		if (!esc_armed)
		{
			printf("ESC is disarmed. Run 'arm' first.\r\n");
			return;
		}

		char *arg = strtok(NULL, " \t\r\n");
		if (!arg)
		{
			printf("Usage: set <0-100>\r\n");
			return;
		}

		int percent = atoi(arg);
		set_target_us(percent_to_us(percent));
		print_status();
		return;
	}

	if (strcmp(cmd, "setus") == 0)
	{
		if (!esc_armed)
		{
			printf("ESC is disarmed. Run 'arm' first.\r\n");
			return;
		}

		char *arg = strtok(NULL, " \t\r\n");
		if (!arg)
		{
			printf("Usage: setus <1000-2000>\r\n");
			return;
		}

		int us = atoi(arg);
		set_target_us((uint16_t)us);
		print_status();
		return;
	}

	if (strcmp(cmd, "accel") == 0)
	{
		char *arg = strtok(NULL, " \t\r\n");
		if (!arg)
		{
			printf("Usage: accel <1-30>\r\n");
			return;
		}

		int step = atoi(arg);
		if (step < 1) step = 1;
		if (step > 30) step = 30;
		accel_step_us = (uint16_t)step;
		printf("accel set to %u us per 20ms\r\n", accel_step_us);
		print_status();
		return;
	}

	if (strcmp(cmd, "decel") == 0)
	{
		char *arg = strtok(NULL, " \t\r\n");
		if (!arg)
		{
			printf("Usage: decel <1-40>\r\n");
			return;
		}

		int step = atoi(arg);
		if (step < 1) step = 1;
		if (step > 40) step = 40;
		decel_step_us = (uint16_t)step;
		printf("decel set to %u us per 20ms\r\n", decel_step_us);
		print_status();
		return;
	}

	if (strcmp(cmd, "maxus") == 0)
	{
		char *arg = strtok(NULL, " \t\r\n");
		if (!arg)
		{
			printf("Usage: maxus <1300-2000>\r\n");
			return;
		}

		int us = atoi(arg);
		if (us < 1300) us = 1300;
		if (us > 2000) us = 2000;
		max_us = (uint16_t)us;
		if (spin_min_us > max_us - 20) spin_min_us = (uint16_t)(max_us - 20);
		if (target_pulse_us > max_us) target_pulse_us = max_us;
		printf("maxus set to %u us\r\n", max_us);
		print_status();
		return;
	}

	if (strcmp(cmd, "spinmin") == 0)
	{
		char *arg = strtok(NULL, " \t\r\n");
		if (!arg)
		{
			printf("Usage: spinmin <1050-1400>\r\n");
			return;
		}

		int us = atoi(arg);
		if (us < 1050) us = 1050;
		if (us > 1400) us = 1400;
		if (us > (int)(max_us - 20)) us = max_us - 20;
		spin_min_us = (uint16_t)us;
		printf("spinmin set to %u us\r\n", spin_min_us);
		print_status();
		return;
	}

	if (strcmp(cmd, "calibrate_arm") == 0)
	{
		if (esc_armed)
		{
			printf("Run 'disarm' first, then power-cycle ESC during calibration.\r\n");
			return;
		}

		calibrate_armed = true;
		printf("Calibration armed. Ensure motor is physically secured and prop removed.\r\n");
		printf("Run 'calibrate_go', then power ESC ON during the MAX pulse window.\r\n");
		return;
	}

	if (strcmp(cmd, "calibrate_go") == 0)
	{
		if (!calibrate_armed)
		{
			printf("Run 'calibrate_arm' first.\r\n");
			return;
		}
		calibrate_armed = false;
		run_calibration();
		esc_armed = false;
		print_status();
		return;
	}

	printf("Unknown command: %s\r\n", cmd);
	print_help();
}

static void print_prompt(void)
{
	printf("> ");
	fflush(stdout);
}

int main()
{
	stdio_init_all();
	sleep_ms(2000);

	esc_init(ESC_GPIO);
	disarm_esc();

	printf("ESC control ready on GP0. Type 'help'. Starts DISARMED.\r\n");
	print_status();
	print_prompt();

	char line[64];
	int idx = 0;
	uint64_t last_slew_us = time_us_64();

	while (true)
	{
		int ch = getchar_timeout_us(0);
		if (ch == PICO_ERROR_TIMEOUT)
		{
			uint64_t now = time_us_64();
			if (now - last_slew_us >= SLEW_TICK_US)
			{
				ramp_update();
				last_slew_us = now;
			}
			sleep_ms(2);
			continue;
		}

		if (ch == '\r' || ch == '\n')
		{
			printf("\r\n");
			if (idx > 0)
			{
				line[idx] = '\0';
				handle_command(line);
				idx = 0;
			}
			print_prompt();
			continue;
		}

		if ((ch == 8 || ch == 127) && idx > 0)
		{
			idx--;
			printf("\b \b");
			fflush(stdout);
			continue;
		}

		if (isprint((unsigned char)ch) && idx < (int)(sizeof(line) - 1))
		{
			line[idx++] = (char)ch;
			putchar(ch);
			fflush(stdout);
		}
	}
}
