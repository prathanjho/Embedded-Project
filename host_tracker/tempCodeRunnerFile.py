if not (1.12 <= ratio_big <= 12.0):
                last_reject = f"big_ratio={ratio_big:.2f}"
                continue
            if ratio_second < 1.06:
                last_reject = f"2nd_ratio={ratio_second:.2f}"
                continue
            if ratio_small > 4.50:
                last_reject = f"small_spread={ratio_small:.2f}"
                continue