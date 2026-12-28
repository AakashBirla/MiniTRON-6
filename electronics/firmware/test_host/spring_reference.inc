  // knee angle, spring torque in Nm from engineering/model.py
  const float spring[][2] = {{-0.22f, 0.193955f}, {-0.40f, 0.310348f}, {-0.58f, 0.441675f}, {-0.76f, 0.581890f}, {-0.94f, 0.720983f}, {-1.12f, 0.847256f}, {-1.30f, 0.949334f}, {-1.48f, 1.017580f}, {-1.66f, 1.044933f}, {-1.84f, 1.027289f}, {-2.02f, 0.963567f}, {-2.20f, 0.855564f}};
  for (auto &s : spring) NEAR(spring_torque(s[0]), s[1], 2e-3);
