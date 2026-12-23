import unittest

from core.waypoint_pass import segment_passes_within, point_to_segment_distance


class SegmentPassesWithinTests(unittest.TestCase):
    def test_endpoint_inside_radius(self):
        self.assertTrue(segment_passes_within((0, 0), (500, 0), (30, 0), 40))

    def test_both_endpoints_outside_but_segment_crosses(self):
        # 폴링 주기 0.2s x 1002mm/s = 약 200mm 이동. 두 표본 모두 반경 밖이지만
        # 그 사이 선분은 노드를 스쳐 지나간다 — 점 판정이면 놓친다.
        self.assertTrue(segment_passes_within((0, 0), (-100, 10), (100, 10), 40))

    def test_segment_misses(self):
        self.assertFalse(segment_passes_within((0, 0), (-100, 500), (100, 500), 40))

    def test_zero_length_segment_is_point_check(self):
        self.assertTrue(segment_passes_within((0, 0), (10, 0), (10, 0), 40))
        self.assertFalse(segment_passes_within((0, 0), (500, 0), (500, 0), 40))

    def test_none_previous_falls_back_to_point_check(self):
        self.assertTrue(segment_passes_within((0, 0), None, (30, 0), 40))
        self.assertFalse(segment_passes_within((0, 0), None, (500, 0), 40))

    def test_clamp_prevents_infinite_line_false_positive(self):
        # 최근접점의 매개변수 t 를 [0,1] 로 자르지 않으면 무한 직선까지 거리를 재서
        # 선분을 통과하지 않는 노드도 양성 판정한다. 실측 로그가 아니라 2026-08-26
        # 계획 검토 때 코드를 읽어 잡은 사례다.
        # t<0 쪽: (5,5)-(10,10) 직선 위에서 원점까지 최단거리는 0 이지만
        # 선분 말단 밖이므로 실제 거리는 7.071 이어야 한다.
        self.assertFalse(segment_passes_within((0, 0), (5, 5), (10, 10), 1))
        # t>1 쪽: 같은 오판이 선분 **진행 방향** 바깥에서도 난다. 로봇이
        # (0,0)->(10,10) 을 지나는 사이 노드가 (15,15) 에 있으면 아직 안 지난
        # 것인데, 클램프가 없으면 t=1.5 로 노드 자리를 그대로 짚어 거리 0 이 된다.
        self.assertFalse(segment_passes_within((15, 15), (0, 0), (10, 10), 1))

    def test_point_to_segment_distance_interior_and_clamped(self):
        # 내부 최근접점: t=0.25 인 (1, 1) 이 최근접, 점 (2, 0) 에서 거리는 sqrt(2)
        dist_interior = point_to_segment_distance((2, 0), (0, 0), (4, 4))
        self.assertAlmostEqual(dist_interior, 1.4142135, places=6)

        # t<0 으로 자른 경우: 무한 직선 위의 최근접점은 선분 밖이므로
        # 클램프 후 선분 시작점 (5, 5) 이 최근접. 점 (0, 0) 에서 거리는 5*sqrt(2)
        dist_clamped = point_to_segment_distance((0, 0), (5, 5), (10, 10))
        self.assertAlmostEqual(dist_clamped, 7.0710678, places=6)

        # t>1 로 자른 경우: 클램프 후 선분 끝점 (10, 10) 이 최근접.
        # 점 (15, 15) 에서 거리는 5*sqrt(2). 클램프가 없으면 t=1.5 라 0 이 나온다.
        dist_clamped_far = point_to_segment_distance((15, 15), (0, 0), (10, 10))
        self.assertAlmostEqual(dist_clamped_far, 7.0710678, places=6)


if __name__ == "__main__":
    unittest.main()
