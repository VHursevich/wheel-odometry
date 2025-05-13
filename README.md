# Two wheels, one pose

```cpp
#include "odometry.hpp"
Pose p{0, 0, 0};
p = advance(p, 0.30, 0.32, 0.44);
```

Supply signed distances traveled by the left and right wheels and the distance between wheels in the same units. The x axis points forward at heading zero. Positive angles turn left.

For a constant wheel speed ratio the center follows an arc. Scaling the midpoint direction by sinc of half the turn recovers its chord and avoids dividing by the tiny difference between nearly equal wheel distances. There is no correction for slip.

Build the four motion checks with `g++ -std=c++17 -Wall -Wextra -pedantic test.cpp -o check && ./check`.
