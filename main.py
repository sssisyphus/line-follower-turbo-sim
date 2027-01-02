from settings import * 
from utils import *
from defines import * 

pg.init()
font = pg.font.Font(None, 26)
screen = pg.display.set_mode((WIDTH,HEIGHT))
clock = pg.time.Clock()
running = True
delta_time = 0.1
movement = [False, False, False, False]
assets = {
    "red_circle": get_image("assets/red-circle.png", [4,4]),
    "green_circle": get_image("assets/green-circle.png", [6,6]),
    "course_1": get_image("assets/course-1.png", [WIDTH-80,HEIGHT-80]),
    "course_2": get_image("assets/course-2.png", [WIDTH-80,HEIGHT-80]),
}
tests = {
    "test_0": {
        "name": "test_0",
        "course_image": assets["course_1"],
        "course_mask": pg.mask.from_surface(assets["course_1"])
    },
    "test_1": {
        "name": "test_1",
        "course_image": assets["course_1"],
        "course_mask": pg.mask.from_surface(assets["course_1"])
    },
    "test_2": {
        "name": "test_2",
        "course_image": assets["course_2"],
        "course_mask": pg.mask.from_surface(assets["course_2"])
    }
}
course_x = 40
course_y = 40

# getting surfaces and masks
circle_surf = pg.Surface((10, 10), pg.SRCALPHA)
pg.draw.circle(circle_surf, GREEN, (5, 5), 2)
circle_mask = pg.mask.from_surface(circle_surf)
course_mask = pg.mask.from_surface(assets["course_2"])

wheel_surf = pg.Surface((6, 12), pg.SRCALPHA)
wheel_surf.fill(ORANGE)

current_course_name = tests["test_0"]["name"]
current_course_image = tests["test_0"]["course_image"]
current_course_mask = tests["test_0"]["course_mask"]

class LineFollower:
    def __init__(self, pos, size):
        self.pos = pos
        self.size = size
        self.image = get_image("assets/pcb-01.png", size)
        self.vel = [0,0]
        self.angle = 0
        self.sim_state = tests["test_0"]["name"]
        self.speed = 5
        self.test_1_speed = 8
        self.test_2_speed = 6
        self.rot_speed = 6
        self.auto_rot_speed = 0.5
        self.sensor_angles = [-36,-30,-24,-18,-12,-5,5,12,18,24,30,36]
        self.adc_vals = [0,0,0,0,0,0,0,0,0,0,0,0]
        self.auto_movement = [0,0]
        self.test_2_start = False
        self.test_2_finished = False
        # --- MCU VALUES 
        # 12 adc sensors 
        # (A0-A3) select lines 
        # (A4)
        # PWMA(B0) PWMB(B1) 
        # AIN1(B12) AIN2(B13) BIN1(B14) BIN2(B15)
        # (C13) BLUE LED 
        # (PB3) YELLOW LED
        # (PC15) button 

        # --- CONST 
        # line sensor consts
        self.NUM_SENSORS = 12 
        self.FIRST_MUX_PIN = 2
        self.LAST_MUX_PIN = 13
        self.CLIBRATION_AVG_SAMPLES = 8
        self.LINE_THRESHOLD = 0
        self.MIDDLE_POS = 6500
        self.MAX_NO_LINE_COUNT = 20
        # motor speed const
        self.MOTOR_SPEED = 100
        self.MAX_PWMA_SPEED = 255
        self.MAX_PWMB_SPEED = 255

        # LINE VALS
        self.sensor_values = [0,0,0,0,0,0,0,0,0,0,0,0]
        self.sum_sensor_values = [0,0,0,0,0,0,0,0,0,0,0,0]
        self.is_on_line: bool = False
        self.not_on_line_count: int = 0 

        # PID 
        self.KP: float = 0.003 # 0.003
        self.KI: float = 0.0002
        self.KD: float = 0.0008 # 0.0008
        self.error: int = 0 
        self.last_error: int = 0 
        # I/O
        self.button_1 = GPIO_PIN_RESET # PC15
        self.blue_led = GPIO_PIN_RESET # PC13 - MCU working led (blinks if error)
        self.yellow_led = GPIO_PIN_RESET # PB3 - STATE led (indicates state)

    def line_follower_init(self):
        pass
    def read_raw_sensor_values(self):
        for i in range(self.first_mux_pin, self.last_mux_pin):
            s0 = (i >> 0) & 1
            s1 = (i >> 1) & 1
            s2 = (i >> 2) & 1
            s3 = (i >> 3) & 1
            '''
            NOTE: MCU CODE
                HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0, s0); do for all 
                HAL_ADC_Start(&hadc1);
                HAL_ADC_PollForConversion(&hadc1, 10);
                adc_values[i] = HAL_ADC_GetValue(&hadc1);
            '''

    def read_line(self) -> int: # return position 
        pos: int = 0 
        active: int = 0 
        self.is_on_line = False
        #self.read_raw_sensor_values() # NOTE: MCU code  

        for i in range(self.NUM_SENSORS):
            if self.sensor_values[i] > self.LINE_THRESHOLD:
                active += 1
                pos += (i + 1) * 1000
                self.not_on_line_count = 0
                self.is_on_line = True
        if active == 0:
            self.not_on_line_count += 1
            return self.MIDDLE_POS
        if active >= 5 and pos/active >= 5000:
            self.test_2_finished = True
            return self.MIDDLE_POS
        
        return pos/active

    def PID_loop(self):
        position: int = self.read_line()
        self.error = self.MIDDLE_POS - position
        delta_error = self.error - self.last_error
        P = self.error*self.KP
        D = delta_error*self.KD

        self.last_error = self.error
        control_signal = P + D # if negative control_signal -> line is on right side 
        pwma_val = self.MOTOR_SPEED - control_signal # A is left?
        pwmb_val = self.MOTOR_SPEED + control_signal
        if pwma_val > self.MAX_PWMA_SPEED:
            pwma_val = self.MAX_PWMA_SPEED
        if pwmb_val > self.MAX_PWMB_SPEED:
            pwmb_val = self.MAX_PWMB_SPEED
        self.set_motors(pwma_val, pwmb_val)

    def set_motors(self, pwma_val, pwmb_val):
        # motors will always be on
        self.auto_movement[0] = pwmb_val
        self.auto_movement[1] = pwma_val
    
    def stop_motors(self):
        self.auto_movement[0] = 0 
        self.auto_movement[1] = 0 

    # --- SIM ONLY 
    def test_0(self, movement):
        self.angle += (movement[3] - movement[1]) * self.rot_speed
        direction = (movement[0] - movement[2]) * self.speed
        rad = math.radians(self.angle - 90)
        self.pos[0] += direction*math.cos(rad)
        self.pos[1] += direction*math.sin(rad)
        self.PID_loop()

    def test_1(self):
        self.angle += (self.auto_movement[1] - self.auto_movement[0]) * self.auto_rot_speed
        direction = (movement[0] - movement[2]) * self.test_1_speed
        rad = math.radians(self.angle - 90)
        self.pos[0] += direction*math.cos(rad)
        self.pos[1] += direction*math.sin(rad)
        self.PID_loop()

    def test_2(self):

        # -------- MCU SETUP 
        self.line_follower_init()
        # replace with simple while loop in MCU 
        if self.button_1 == GPIO_PIN_RESET and self.test_2_start == 0 and self.is_on_line == True:
            self.yellow_led = not self.yellow_led
            print("waiting to start...")
            return
        self.yellow_led = GPIO_PIN_SET

        # -------- MCU RUN loop 
        if self.test_2_start and not self.test_2_finished:
            # ------- for SIM only 
            print("racing")
            self.angle += (self.auto_movement[1] - self.auto_movement[0]) * self.auto_rot_speed
            direction = self.test_2_speed
            rad = math.radians(self.angle - 90)
            self.pos[0] += direction*math.cos(rad)
            self.pos[1] += direction*math.sin(rad)
            # ---------------------
            
            # ------- on MCU 
            self.PID_loop()
            if not self.is_on_line:
                pass
            if self.not_on_line_count > self.MAX_NO_LINE_COUNT:
                self.test_2_start = False
                self.test_2_finished = False
                self.stop_motors()
                # ENDLESS WHILE LOOP 
            return
            # -------------
        if self.test_2_finished:
            print("finished race")
            self.yellow_led = self.yellow_led
            self.blue_led = self.blue_led
            self.stop_motors()
            return
        if not self.is_on_line:
            print("no longer on line")
            self.yellow_led = 1
            self.blue_led = not self.blue_led 
            self.stop_motors()
            return 
    def reset_values(self):
        self.test_2_start = False
        self.test_2_finished = False
        self.is_on_line = False
        self.not_on_line_count = 0 

    def update(self, movement):
        if self.sim_state == tests["test_0"]["name"]:
            self.test_0(movement)
        elif self.sim_state == tests["test_1"]["name"]:
            self.test_1()
        elif self.sim_state == tests["test_2"]["name"]:
            self.test_2()
        
    def render(self, surf):
        img = pg.transform.rotate(self.image, -self.angle)
        img_rect = img.get_rect(center=(self.pos[0], self.pos[1]))
        surf.blit(img, img_rect)

        rad_yellow_angle = math.radians(self.angle)
        end_yellow_x = self.pos[0] + math.cos(rad_yellow_angle)*12
        end_yellow_y = self.pos[1] + math.sin(rad_yellow_angle)*12
        if self.yellow_led:
            pg.draw.circle(surf, YELLOW, (end_yellow_x, end_yellow_y), 2)

        rad_blue_angle = math.radians(self.angle + 180)
        end_blue_x = self.pos[0] + math.cos(rad_blue_angle)*12
        end_blue_y = self.pos[1] + math.sin(rad_blue_angle)*12
        if self.blue_led:
            pg.draw.circle(surf, BLUE, (end_blue_x, end_blue_y), 2)

        rad_wheel_1_angle = math.radians(self.angle)
        end_wheel_1_x = self.pos[0] + math.cos(rad_wheel_1_angle)*18
        end_wheel_1_y = self.pos[1] + math.sin(rad_wheel_1_angle)*18
        wheel_1 = pg.transform.rotate(wheel_surf, -self.angle)
        wheel_1_rect = wheel_1.get_rect(center=(end_wheel_1_x, end_wheel_1_y))
        screen.blit(wheel_1, wheel_1_rect)

        rad_wheel_2_angle = math.radians(self.angle + 180)
        end_wheel_2_x = self.pos[0] + math.cos(rad_wheel_2_angle)*18
        end_wheel_2_y = self.pos[1] + math.sin(rad_wheel_2_angle)*18
        wheel_2 = pg.transform.rotate(wheel_surf, -self.angle)
        wheel_2_rect = wheel_2.get_rect(center=(end_wheel_2_x, end_wheel_2_y))
        screen.blit(wheel_2, wheel_2_rect)

        # --- LINE SENSORS 
        frwd_angle = self.angle - 90
        rad_frwd_angle = math.radians(frwd_angle)
        end_pos = (self.pos[0] + math.cos(rad_frwd_angle)*40, self.pos[1] + math.sin(rad_frwd_angle)*40)
        pg.draw.line(surf, BLACK, (self.pos[0], self.pos[1]), end_pos, width=1)

        for i in range(self.NUM_SENSORS):
            angle = frwd_angle + self.sensor_angles[i]
            rad_angle = math.radians(angle)
            end_x = self.pos[0] + math.cos(rad_angle)*40
            end_y = self.pos[1] + math.sin(rad_angle)*40

            circle_top_left_x = end_x - 3
            circle_top_left_y = end_y - 3
            overlap_x = circle_top_left_x - course_x
            overlap_y = circle_top_left_y - course_y
            
            color = GREEN
            if current_course_mask.overlap(circle_mask, (overlap_x, overlap_y)):
                color = GREEN  
                self.adc_vals[i] = 1
                self.sensor_values[i] = 1
            else:
                color = RED
                self.adc_vals[i] = 0
                self.sensor_values[i] = 0
            pg.draw.circle(surf, color, (int(end_x), int(end_y)), 2)

line_follower_1 = LineFollower([CENTER[0], CENTER[1]], [32,12])

while running:
    # -------------------- UPDATE ---------------------- #
    fps = clock.get_fps()
    pg.display.set_caption(f"FPS: {fps:.2f}")
    delta_time = clock.tick(FPS)
    delat_time = max(0.001, min(0.1, delta_time))
    # -------------------- CHECK INPUTS -------------------- #
    for e in pg.event.get():
        if e.type == pg.QUIT:
            running = False
        if e.type == pg.KEYDOWN:
            if e.key == pg.K_ESCAPE: 
                running = False
            if e.key == pg.K_w:
                movement[0] = True
            if e.key == pg.K_a:
                movement[1] = True
            if e.key == pg.K_s:
                movement[2] = True
            if e.key == pg.K_d:
                movement[3] = True
            if e.key == pg.K_r:
                line_follower_1.pos = [CENTER[0], CENTER[1]]   
                line_follower_1.test_2_finished = False
                line_follower_1.test_2_start = False
                line_follower_1.not_on_line_count = 0         
            if e.key == pg.K_0:
                line_follower_1.sim_state = tests["test_0"]["name"]
                current_course_image = tests["test_0"]["course_image"]
                current_course_mask = tests["test_0"]["course_mask"]
            if e.key == pg.K_1:
                line_follower_1.sim_state = tests["test_1"]["name"]
                current_course_image = tests["test_1"]["course_image"]
                current_course_mask = tests["test_1"]["course_mask"]
            if e.key == pg.K_2:
                line_follower_1.sim_state = tests["test_2"]["name"]
                current_course_image = tests["test_2"]["course_image"]
                current_course_mask = tests["test_2"]["course_mask"]
            if e.key == pg.K_e:
                line_follower_1.button_1 = GPIO_PIN_SET
                line_follower_1.test_2_start = False
                line_follower_1.test_2_finished = False
                line_follower_1.is_on_line = False
                line_follower_1.not_on_line_count = 0
                line_follower_1.test_2_start = True
        if e.type == pg.KEYUP:
            if e.key == pg.K_w:
                movement[0] = False
            if e.key == pg.K_a:
                movement[1] = False
            if e.key == pg.K_s:
                movement[2] = False
            if e.key == pg.K_d:
                movement[3] = False
            if e.key == pg.K_e:
                line_follower_1.button_1 = GPIO_PIN_RESET
    # ---------------------- RENDER ------------------------ # 
    # ------ BACKGROUND ------ # 
    screen.fill(WHITE)
    screen.blit(current_course_image, [course_x, course_y])

    # ------ ROBOT ------ #
    line_follower_1.update(movement)
    line_follower_1.render(screen)
    # ------- TEXT ------ # 
    text_1 = text_surface(f'sim state: {line_follower_1.sim_state}', 16, False, BLACK, 'arial,helvetica,sans')
    screen.blit(text_1, (10,5))

    button_1_text = text_surface(f'button 1: {line_follower_1.button_1}', 16, False, BLACK, 'arial,helvetica,sans')
    screen.blit(button_1_text, (10,20))
    blue_led_text = text_surface(f'blue led: {line_follower_1.blue_led}', 16, False, BLACK, 'arial,helvetica,sans')
    screen.blit(blue_led_text, (10,35))
    yellow_led_text = text_surface(f'yellow led: {line_follower_1.yellow_led}', 16, False, BLACK, 'arial,helvetica,sans')
    screen.blit(yellow_led_text, (10,50))

    pg.display.flip()
    pg.display.update()
    
pg.quit()