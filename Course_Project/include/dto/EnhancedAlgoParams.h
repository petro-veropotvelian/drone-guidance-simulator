#ifndef ENHANCEDALGOPARAMS_H
#define ENHANCEDALGOPARAMS_H
struct EnhancedAlgoParams
{
   bool             enabled               {false}; // --algorithm enhanced
   unsigned long    pursuitIterations     {0};     // --pursuit-iterations
   unsigned long    validationWindow      {0};     // --validation-window
   double           validationTol         {0.0};   // --validation-tol
   unsigned long    maxValidationAttempts {0};     // --max-validation-attempts
};
#endif // ENHANCEDALGOPARAMS_H