#ifndef AMMOPARAMS_H
#define AMMOPARAMS_H

struct AmmoParams
{
   float mass {0.0f};                  // (kg)
   float drag {0.0f};                  // drag coeficient
   float lift {0.0f};                  // lift coeficient
};
#endif // AMMOPARAMS_H