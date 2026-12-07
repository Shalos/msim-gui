#pragma once

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace mse
{
    // Limits of an expression. Expression::Parse refuses a text beyond them with an error, so none of them can be
    // exceeded when an expression is evaluated.
    // Longest text in bytes: far above any formula typed into a field. It also bounds the compiled program, because
    // every instruction comes from at least one byte of the text.
    inline constexpr uint32_t ExpressionMaxLength = 4096;
    // Deepest nesting of parentheses, function calls, signs and exponents of '^' together. It bounds the recursion of
    // the parser (a few small stack frames per level).
    inline constexpr uint32_t ExpressionMaxDepth = 64;
    // Most intermediate values an evaluation holds at once: the size of the value stack of Expression::Evaluate, which
    // lives on the C stack (64 values of three doubles, 1536 bytes).
    inline constexpr uint32_t ExpressionMaxStack = 64;
    // Most instructions of a compiled program; the bound that the text length implies.
    inline constexpr uint32_t ExpressionMaxProgram = ExpressionMaxLength;

    // The value of an expression f(t) at one t, with its first and second derivative with respect to t.
    struct ExpressionValue
    {
        double Value = 0.0;
        double First = 0.0;
        double Second = 0.0;
    };

    // True if the value and both derivatives are finite numbers.
    bool isFinite(const ExpressionValue& value);

    // A user parameter: a named number that an expression may use. It is a constant with respect to t.
    struct ExpressionParameter
    {
        std::string Name;
        double Value = 0.0;
    };

    // Why a text is not an expression. Position is the 0-based byte offset into the text where the problem is (the
    // length of the text if the text ends too early); it is 0 for a problem with the parameter list.
    struct ExpressionError
    {
        uint32_t Position = 0;
        std::string Message;
    };

    // The operations of a compiled expression (a postfix program). Internal to Expression.
    enum class ExpressionOp : uint8_t
    {
        NUMBER,
        TIME,
        ADD,
        SUBTRACT,
        MULTIPLY,
        DIVIDE,
        POWER,
        NEGATE,
        SIN,
        COS,
        TAN,
        ASIN,
        ACOS,
        ATAN,
        ATAN2,
        SINH,
        COSH,
        TANH,
        EXP,
        LOG,
        LOG10,
        SQRT,
        ABS,
        MIN,
        MAX,
        STEP,
        VARIABLE
    };

    // One instruction of a compiled expression. Number is the value of ExpressionOp::NUMBER and the index of the
    // variable of ExpressionOp::VARIABLE; the other operations do not use it.
    struct ExpressionInstruction
    {
        ExpressionOp Op = ExpressionOp::NUMBER;
        double Number = 0.0;
    };

    // A name the expression language defines: the variable t and the constants (Arity 0; Number is a constant's
    // value) and the functions (Arity is the number of arguments).
    struct ExpressionSymbol
    {
        std::string_view Name;
        ExpressionOp Op = ExpressionOp::NUMBER;
        uint32_t Arity = 0;
        double Number = 0.0;
    };

    // Where the grammar takes an operator: between the terms of a sum, between the factors of a product, in front of
    // an operand as its sign, or between a base and its exponent.
    enum class ExpressionOperatorLevel : uint8_t
    {
        SUM,
        PRODUCT,
        SIGN,
        POWER
    };

    // An operator of the expression language. Emits is false for the sign '+', which compiles to nothing.
    struct ExpressionOperator
    {
        char Character = '+';
        ExpressionOperatorLevel Level = ExpressionOperatorLevel::SUM;
        ExpressionOp Op = ExpressionOp::ADD;
        bool Emits = true;
    };

    // Every name and every operator of the language: the tables the parser itself looks names and operators up in,
    // so a list made from them (a document, a test that wants every function used) cannot miss one.
    std::span<const ExpressionSymbol> getExpressionSymbols();
    std::span<const ExpressionOperator> getExpressionOperators();

    // A function of time typed by the user, f(t), compiled once and then evaluated with its first and second derivative
    // by forward-mode automatic differentiation (the derivatives are exact up to rounding, not finite differences).
    //
    // Syntax:
    //   numbers      12  1.5  .5  1.  1e-3  2.5E+4 (decimal only)
    //   names        t (the variable), pi, e (constants), the user parameters given to Parse
    //   operators    + - * / ^ with the usual precedence, unary + and -, parentheses.
    //                ^ binds tighter than a sign on its left and is right associative, and its exponent may have a
    //                sign: -2^2 = -4, 2^3^2 = 512, 2^-3 = 0.125
    //   functions    sin cos tan asin acos atan atan2(y, x) sinh cosh tanh exp log (natural) log10 sqrt abs pow(x, y)
    //                min(a, b) max(a, b) step(x) (1 for x >= 0, else 0)
    //   spaces and tabs between tokens are ignored; names are case sensitive.
    //
    // Derivatives where a function has a kink: abs has the first derivative 0 at 0; min and max take the value and the
    // derivatives of the selected argument (the first one if both are equal); step has the derivatives 0 everywhere.
    // x^y and pow(x, y) with an exponent that does not depend on t work for every base the power itself is defined
    // for (a negative base with an integer exponent included); with an exponent that depends on t the base must be
    // positive. A subexpression that does not depend on t has the derivatives 0 even where the function's own
    // derivative is infinite (sqrt(0)).
    //
    // Evaluation never fails: outside a function's domain (sqrt(-1), log(0), 1/0) the result holds infinities or NaN,
    // as the floating-point operations give them. Check with isFinite.
    class Expression
    {
        public:
        // Compiles a text. Parameter values are copied into the compiled expression: a later change of `parameters`
        // has no effect on it. Returns nothing and fills `error` (position and a message that names what was found and
        // what was expected) if the text is not an expression, is beyond one of the limits above, or if the parameter
        // list is wrong: a name that is not an identifier ([A-Za-z_][A-Za-z0-9_]*), that is given twice, or that is the
        // name of the variable, a constant or a function. `error` is left alone on success.
        static std::optional<Expression> Parse(std::string_view text, std::span<const ExpressionParameter> parameters, ExpressionError& error);
        // The same for an expression that may also use variables: names whose values are given to every evaluation
        // (Evaluate(t, values)), in the order of `variables`. A formula over recorded signals is evaluated like this,
        // sample by sample. The names follow the rules of parameter names and must differ from them.
        static std::optional<Expression> Parse(std::string_view text, std::span<const ExpressionParameter> parameters, std::span<const std::string> variables, ExpressionError& error);

        // f(t), f'(t) and f''(t). A pure function of t: no heap allocation, no state, safe to call from several threads
        // at once. An expression with variables takes them as 0 here.
        ExpressionValue Evaluate(double t) const;
        // The same with the values of the variables, one per name given to Parse and in that order; a value that is
        // missing counts as 0. Variables are constants with respect to t: they add nothing to the derivatives.
        ExpressionValue Evaluate(double t, std::span<const double> variables) const;

        // False if `t` does not occur in the text; the expression is then a constant (for given variables).
        bool DependsOnTime() const;
        // Number of variable names given to Parse.
        uint32_t GetVariableCount() const;
        // The text as it was given to Parse.
        const std::string& GetText() const;

        private:
        Expression() = default;

        std::string mText;
        std::vector<ExpressionInstruction> mProgram;  // postfix; never empty; needs at most ExpressionMaxStack values
        bool mDependsOnTime = false;
        uint32_t mVariableCount = 0;
    };
}
