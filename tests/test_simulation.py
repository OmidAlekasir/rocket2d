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
        self.assertAlmostEqual(sim.rocket.vx, 0.0, places=5)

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
        self.assertLessEqual(abs(sim.touchdown_x - sim.landing_x), sim.PAD_RADIUS)
        self.assertLessEqual(abs(sim.touchdown_vx), sim.SAFE_TOUCHDOWN_HORIZONTAL_SPEED)
        self.assertLessEqual(abs(sim.touchdown_vy), sim.SAFE_TOUCHDOWN_SPEED)
        self.assertEqual(sim.landings, 1)

    def test_pid_lands_at_a_nondefault_lz(self):
        sim = RocketSimulation()
        sim.set_sites(-500.0, 5_000.0)
        sim.launch()
        for _ in range(60_000):
            sim.step(0.02)
            if sim.phase in ("LANDED", "CRASHED"):
                break

        self.assertEqual(sim.phase, "LANDED")
        self.assertTrue(sim.recovery_success)
        self.assertLessEqual(abs(sim.touchdown_x - sim.landing_x), sim.PAD_RADIUS)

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
        sim.rocket.x = sim.landing_x + sim.PAD_RADIUS + 1
        sim.rocket.y = sim.body_half_height(sim.rocket.angle) + 0.01
        sim.rocket.vy = -1.0
        sim.elapsed = 1.0
        sim.step(0.01)

        self.assertEqual(sim.phase, "CRASHED")
        self.assertFalse(sim.recovery_success)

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
