#ifndef AMMOPARAMS_H
#define AMMOPARAMS_H
constexpr int AMMO_NAME_MAX = 32;     // maximum of visible characters
struct AmmoParams
{
   char  name[AMMO_NAME_MAX] {'\0'};
   float mass {0.0f};                  // (kg)
   float drag {0.0f};                  // drag coeficient
   float lift {0.0f};                  // lift coeficient
};
#endif // AMMOPARAMS_H