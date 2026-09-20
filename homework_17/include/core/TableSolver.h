#ifndef TABLESOLVER_H
#define TABLESOLVER_H

#include "BallisticTable.h"
#include "interfaces/IBallisticSolver.h"
#include <string>

class CTableSolver : public IBallisticSolver
{
   BallisticTable m_table;
   bool b_valid {false};
public:
   explicit CTableSolver(const std::string &path) { b_valid = m_table.load(path); }
   inline bool isValid() const { return b_valid; }

   BallisticResult solve(float altitude, float attackSpeed,
                         const AmmoParams &ammo) override;
};
#endif // TABLESOLVER_H