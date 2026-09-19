#ifndef BALLISTICTABLE_H
#define BALLISTICTABLE_H
#include <vector>
#include <string>

struct BallisticTable
{
   // 5 axes — each with its own set of nodes (non-uniform spacing)
   std::vector<float> axisZ0;  // height
   std::vector<float> axisV0;  // velocity
   std::vector<float> axisM;   // mass
   std::vector<float> axisD;   // drag
   std::vector<float> axisL;   // lift
   
   // Result at each grid node
   struct Result
   {
      float t      {0.0f};    // flight time
      float hDist  {0.0f};    // horizontal distance
   };

   // Flat array of size |Z0| * |V0| * |M| * |D| * |L|
   std::vector<Result> data;

   // Index in the flat array: [iZ0][iV0][iM][iD][iL]
   inline std::size_t index(int iz, int iv, int im, int id, int il) const 
   {
      return (((static_cast<std::size_t>(iz) * axisV0.size() + iv)
                                             * axisM.size()  + im)
                                             * axisD.size()  + id)
                                             * axisL.size()  + il;
   }

   inline const Result& at(int iz, int iv, int im, int id, int il) const
   {
      return data[index(iz, iv, im, id, il)];
   }

   // Loading from a text file
   bool load(const std::string& path);

   Result lookup(float Z0, float V0, float m, float d, float l) const;
};
#endif // BALLISTICTABLE_H