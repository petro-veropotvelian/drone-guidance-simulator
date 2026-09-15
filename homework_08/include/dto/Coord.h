#ifndef COORD_H
#define COORD_H

#include "common/Debug.h"
#include <cmath>
#include <iomanip>
#include <limits>
#include <ostream>
struct Coord
{
   // Fields of the structure:
   float x {0.0f};                     // (m)
   float y {0.0f};                     // (m)
   
   // Methods and oveloaded operators:   
   // Addition of coordinates
   Coord operator+(const Coord &other) const
   {
      Coord result;
      result.x = x + other.x;
      result.y = y + other.y;
      return result;
   }
   
   //Subtraction of coordinates
   Coord operator-(const Coord &other) const
   {
      Coord result;
      result.x = x - other.x;
      result.y = y - other.y;
      return result;
   }

   // Multiplication by a scalar
   Coord operator*(float s) const
   {
      Coord result;
      result.x = x * s;
      result.y = y * s;
      return result;
   }

   // Division by a scalar
   Coord operator/(float s) const
   {
      const float eps = std::numeric_limits<float>::epsilon();
      if (std::fabs(s) <= eps)
      {
#if ENABLE_DEBUG
         DEBUG("Division by zero (or near zero) in Coord::operator/; returning zero vector.");
#endif
         return Coord{0.0f, 0.0f};
      }
      Coord result;
      result.x = x / s;
      result.y = y / s;
      return result;
   }

   // Comparison (with epsilon for floating point)
   bool operator==(const Coord &other) const
   {
      const float eps = 1e-6f;
      return (std::fabs(x - other.x) <= eps) && (std::fabs(y - other.y) <= eps);
   }

   // Distance between two points (this point and `other` point)
   float distance(const Coord &other) const
   {
      const double dx = static_cast<double>(x) - static_cast<double>(other.x);
      const double dy = static_cast<double>(y) - static_cast<double>(other.y);
      return static_cast<float> (std::sqrt(dx * dx + dy * dy));
   }

   // Magnitude (length) of this coordinate treated as a vector from origib,
   // Use this when *this represents a delta or difference vector, not a point
   float magnitude() const
   {
      const double dx = static_cast<double>(x);
      const double dy = static_cast<double>(y);
      return static_cast<float>(std::sqrt(dx * dx + dy * dy));
   }

   // Unit vector from this to other (returs zero vector if distance is zero)
   Coord normalize(const Coord &other) const
   {
      Coord delta = this->operator-(other);
      float dist = this->distance(other);
      const float eps = std::numeric_limits<float>::epsilon();
      if (dist <= eps)
      {
#if ENABLE_DEBUG
         DEBUG("Attempt to normalize zero-length vector in Coord::normalize; returning zero vector.");
#endif
         return Coord{0.0f, 0.0f};
      }
      return delta / dist;
   }
   inline friend std::ostream& operator << (std::ostream &os, const Coord &crd)
   {
      std::ios oldState(nullptr);
      oldState.copyfmt(os);  // save current formatting  
      os << std::fixed << std::setprecision(3);
      os << "x: " << crd.x << "; y: "<<  crd.y << ";";
      os.copyfmt(oldState); // restore previous formatting
      return os; 
   }
};

#endif // COORD_H