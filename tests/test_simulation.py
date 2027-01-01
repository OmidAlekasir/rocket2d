import unittest

from simulation import RocketSimulation


class RocketSimulationTests(unittest.TestCase):
    def test_launch_uses_vertical_full_thrust_ascent(self):
        sim = RocketSimulation()
        self.assertTrue(sim.launch())
        self.assertFalse(sim.launch())
        sim.step(0.2)

        self.assertEqual(sim.phase, "AUTO ASCENT")
        self.assertEqual(sim.nozzle_command_deg, 0.0)
        self.assertAlmostEqual(sim.throttle_percent, 100.0)
        self.assertAlmostEqual(sim.rocket.thrust, sim.SEA_LEVEL_THRUST, delta=5_000.0)
        self.assertGreater(sim.rocket.vy, 0.0)
        self.assertAlmostEqual(sim.relative_vx, 0.0, delta=1e-4)

    def test_skip_ascent_starts_landing_controller_at_selected_altitude(self):
        sim = RocketSimulation()
        sim.set_ascent_target_altitude(5_000.0)

        self.assertTrue(sim.launch(skip_ascent=True))

        self.assertEqual(sim.phase, "AUTO LANDING")
        self.assertGreaterEqual(sim.altitude, 5_000.0)
        self.assertLessEqual(abs(sim.rocket.vy), 0.5)
        self.assertLess(sim.max_altitude, 5_025.0)
        self.assertLess(sim.rocket.fuel, sim.FUEL_CAPACITY)
        self.assertGreater(sim.elapsed, 0.0)

    def test_skip_ascent_can_recover_at_the_default_lz(self):
        sim = RocketSimulation()
        sim.launch(skip_ascent=True)
        for _ in range(60_000):
            sim.step(0.02)
            if sim.phase in ("LANDED", "CRASHED"):
                break

        self.assertEqual(sim.phase, "LANDED")
        self.assertTrue(sim.recovery_success)
        self.assertLessEqual(abs(sim.touchdown_x - sim.landing_pad_x), sim.PAD_RADIUS)
        self.assertLess(abs(sim.touchdown_angle), 0.02)
        self.assertLess(
            abs(sim.touchdown_angular_rate),
            sim.SAFE_TOUCHDOWN_ANGULAR_RATE,
        )

    def test_earth_rotation_moves_both_pads_and_carries_booster(self):
        sim = RocketSimulation()
        sim.launch()
        self.assertAlmostEqual(sim.relative_vx, 0.0, delta=1e-10)
        start_pad_x = sim.landing_pad_x
        start_elapsed = sim.elapsed
        sim.step(1.0)

        self.assertAlmostEqual(
            sim.landing_pad_x - start_pad_x,
            sim.GROUND_ROTATION_SPEED * (sim.elapsed - start_elapsed),
            places=5,
        )
        self.assertAlmostEqual(
            sim.launch_pad_x - sim.launch_x,
            sim.GROUND_ROTATION_SPEED * sim.elapsed,
            places=5,
        )
        self.assertTrue(sim.relative_vx < 0.0)

    def test_ascent_target_hands_off_to_pid_landing(self):
        sim = RocketSimulation()
        sim.set_ascent_target_altitude(1_000.0)
        sim.launch()

        for _ in range(10_000):
            sim.step(0.02)
            if sim.phase == "AUTO LANDING":
                break

        self.assertEqual(sim.phase, "AUTO LANDING")
        self.assertGreaterEqual(sim.altitude, 1_000.0)
        self.assertLess(sim.altitude, 1_100.0)
        self.assertLess(sim.throttle_percent, 100.0)
        self.assertLessEqual(abs(sim.nozzle_command_deg), 5.0)

    def test_pid_automatically_recovers_at_default_lz(self):
        sim = RocketSimulation()
        sim.launch()
        for _ in range(60_000):
            sim.step(0.02)
            if sim.phase in ("LANDED", "CRASHED"):
                break

        self.assertEqual(sim.phase, "LANDED")
        self.assertTrue(sim.recovery_success)
        self.assertLessEqual(abs(sim.touchdown_x - sim.landing_pad_x), sim.PAD_RADIUS)
        self.assertLessEqual(abs(sim.touchdown_vx), sim.SAFE_TOUCHDOWN_HORIZONTAL_SPEED)
        self.assertLessEqual(abs(sim.touchdown_vy), sim.SAFE_TOUCHDOWN_SPEED)
        self.assertLess(abs(sim.touchdown_angle), sim.SAFE_TOUCHDOWN_ANGLE)
        self.assertLess(
            abs(sim.touchdown_angular_rate),
            sim.SAFE_TOUCHDOWN_ANGULAR_RATE,
        )
        self.assertGreater(sim.rocket.fuel, 150_000.0)
        self.assertEqual(sim.landings, 1)

    def test_pid_lands_at_a_nondefault_lz(self):
        sim = RocketSimulation()
        sim.set_sites(-500.0, 2_000.0)
        sim.launch()
        for _ in range(60_000):
            sim.step(0.02)
            if sim.phase in ("LANDED", "CRASHED"):
                break

        self.assertEqual(sim.phase, "LANDED")
        self.assertTrue(sim.recovery_success)
        self.assertLessEqual(abs(sim.touchdown_x - sim.landing_pad_x), sim.PAD_RADIUS)

    def test_ascent_apogee_stays_close_to_selected_target(self):
        for target_altitude in (1_000.0, 10_000.0, 100_000.0):
            with self.subTest(target_altitude=target_altitude):
                sim = RocketSimulation()
                sim.set_ascent_target_altitude(target_altitude)
                sim.launch()
                for _ in range(6_000):
                    sim.step(0.05)
                    if sim.phase != "AUTO ASCENT":
                        break

                self.assertEqual(sim.phase, "AUTO LANDING")
                self.assertLessEqual(
                    abs(sim.max_altitude - target_altitude), 50.0
                )
                self.assertLessEqual(abs(sim.rocket.vy), 0.5)

    def test_atmospheric_density_and_pressure_decrease_with_altitude(self):
        sea_level_density, sea_level_pressure = RocketSimulation.atmosphere(0)
        high_density, high_pressure = RocketSimulation.atmosphere(10_000)

        self.assertEqual(sea_level_density, RocketSimulation.SEA_LEVEL_DENSITY)
        self.assertEqual(sea_level_pressure, RocketSimulation.SEA_LEVEL_PRESSURE)
        self.assertGreater(sea_level_density, high_density)
        self.assertGreater(sea_level_pressure, high_pressure)

    def test_touchdown_outside_selected_lz_is_not_recovered(self):
        sim = RocketSimulation()
        sim.set_sites(0.0, 500.0)
        sim.launch()
        sim.phase = "AUTO LANDING"
        sim.rocket.fuel = 0.0
        sim.rocket.x = sim.landing_pad_x + sim.PAD_RADIUS + 1
        sim.rocket.y = sim.body_half_height(sim.rocket.angle) + 0.01
        sim.rocket.vx = sim.GROUND_ROTATION_SPEED
        sim.rocket.vy = -1.0
        sim.elapsed = 1.0
        sim.step(0.01)

        self.assertEqual(sim.phase, "CRASHED")
        self.assertFalse(sim.recovery_success)

    def test_touchdown_on_pad_stops_at_elevated_deck(self):
        sim = RocketSimulation()
        sim.set_sites(0.0, 500.0)
        sim.launch()
        sim.phase = "AUTO LANDING"
        sim.rocket.fuel = 0.0
        sim.elapsed = 0.03
        sim.rocket.x = sim.landing_pad_x
        sim.rocket.y = (
            sim.body_half_height(sim.rocket.angle)
            + sim.PAD_DECK_HEIGHT
            + 0.01
        )
        sim.rocket.vx = sim.GROUND_ROTATION_SPEED
        sim.rocket.vy = -2.0

        sim.step(0.01)

        self.assertEqual(sim.phase, "LANDED")
        self.assertAlmostEqual(sim.touchdown_surface_height, sim.PAD_DECK_HEIGHT)
        self.assertAlmostEqual(
            sim.rocket.y,
            sim.body_half_height(sim.rocket.angle) + sim.PAD_DECK_HEIGHT,
        )
        self.assertAlmostEqual(sim.altitude, sim.PAD_DECK_HEIGHT)

    def test_ascent_target_has_a_validated_range(self):
        sim = RocketSimulation()
        sim.set_ascent_target_altitude(25_000.0)
        self.assertEqual(sim.ascent_target_altitude, 25_000.0)
        with self.assertRaises(ValueError):
            sim.set_ascent_target_altitude(0.0)

    def test_reset_preserves_sites_and_recovery_count(self):
        sim = RocketSimulation()
        sim.set_sites(-250.0, 900.0)
        sim.landings = 2
        sim.launch()
        sim.reset()

        self.assertEqual(sim.phase, "READY")
        self.assertEqual(sim.rocket.fuel, sim.FUEL_CAPACITY)
        self.assertEqual(sim.launch_x, -250.0)
        self.assertEqual(sim.landing_x, 900.0)
        self.assertEqual(sim.landings, 2)


if __name__ == "__main__":
    unittest.main()
