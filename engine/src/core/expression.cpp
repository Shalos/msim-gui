#include "expression.h"

#include <charconv>
#include <cmath>
#include <numbers>
#include <system_error>

namespace mse
{
    namespace
    {
        // The names the language defines: what getExpressionSymbols returns.
        using Symbol = ExpressionSymbol;

        constexpr Symbol Symbols[] = {
            {"t", ExpressionOp::TIME, 0, 0.0},
            {"pi", ExpressionOp::NUMBER, 0, std::numbers::pi},
            {"e", ExpressionOp::NUMBER, 0, std::numbers::e},
            {"sin", ExpressionOp::SIN, 1, 0.0},
            {"cos", ExpressionOp::COS, 1, 0.0},
            {"tan", ExpressionOp::TAN, 1, 0.0},
            {"asin", ExpressionOp::ASIN, 1, 0.0},
            {"acos", ExpressionOp::ACOS, 1, 0.0},
            {"atan", ExpressionOp::ATAN, 1, 0.0},
            {"atan2", ExpressionOp::ATAN2, 2, 0.0},
            {"sinh", ExpressionOp::SINH, 1, 0.0},
            {"cosh", ExpressionOp::COSH, 1, 0.0},
            {"tanh", ExpressionOp::TANH, 1, 0.0},
            {"exp", ExpressionOp::EXP, 1, 0.0},
            {"log", ExpressionOp::LOG, 1, 0.0},
            {"log10", ExpressionOp::LOG10, 1, 0.0},
            {"sqrt", ExpressionOp::SQRT, 1, 0.0},
            {"abs", ExpressionOp::ABS, 1, 0.0},
            {"pow", ExpressionOp::POWER, 2, 0.0},
            {"min", ExpressionOp::MIN, 2, 0.0},
            {"max", ExpressionOp::MAX, 2, 0.0},
            {"step", ExpressionOp::STEP, 1, 0.0},
        };

        // The operators the language defines: what getExpressionOperators returns.
        constexpr ExpressionOperator Operators[] = {
            {'+', ExpressionOperatorLevel::SUM, ExpressionOp::ADD, true},
            {'-', ExpressionOperatorLevel::SUM, ExpressionOp::SUBTRACT, true},
            {'*', ExpressionOperatorLevel::PRODUCT, ExpressionOp::MULTIPLY, true},
            {'/', ExpressionOperatorLevel::PRODUCT, ExpressionOp::DIVIDE, true},
            {'+', ExpressionOperatorLevel::SIGN, ExpressionOp::NUMBER, false},
            {'-', ExpressionOperatorLevel::SIGN, ExpressionOp::NEGATE, true},
            {'^', ExpressionOperatorLevel::POWER, ExpressionOp::POWER, true},
        };

        // The operator of a level that a character is, or nullptr.
        const ExpressionOperator* findOperator(char c, ExpressionOperatorLevel level)
        {
            for(const ExpressionOperator& candidate : Operators)
            {
                if(candidate.Character == c && candidate.Level == level)
                    return &candidate;
            }
            return nullptr;
        }

        // Longest name quoted in an error message; a longer one is cut and marked with "...".
        constexpr uint32_t MaxQuotedName = 32;

        const Symbol* findSymbol(std::string_view name)
        {
            for(const Symbol& symbol : Symbols)
            {
                if(symbol.Name == name)
                    return &symbol;
            }
            return nullptr;
        }

        bool isDigit(char c)
        {
            return c >= '0' && c <= '9';
        }

        bool isNameStart(char c)
        {
            return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_';
        }

        bool isNamePart(char c)
        {
            return isNameStart(c) || isDigit(c);
        }

        bool isName(std::string_view text)
        {
            if(text.empty() || !isNameStart(text[0]))
                return false;
            for(char c : text)
            {
                if(!isNamePart(c))
                    return false;
            }
            return true;
        }

        std::string quoteName(std::string_view name)
        {
            if(name.size() > MaxQuotedName)
                return "'" + std::string(name.substr(0, MaxQuotedName)) + "...'";
            return "'" + std::string(name) + "'";
        }

        // How the stack of values changes with an operation: a number or t adds one value, an operation with one
        // argument replaces its argument, one with two arguments replaces both by one.
        int32_t stackChange(ExpressionOp op)
        {
            switch(op)
            {
            case ExpressionOp::NUMBER:
            case ExpressionOp::TIME:
            case ExpressionOp::VARIABLE:
                return 1;
            case ExpressionOp::ADD:
            case ExpressionOp::SUBTRACT:
            case ExpressionOp::MULTIPLY:
            case ExpressionOp::DIVIDE:
            case ExpressionOp::POWER:
            case ExpressionOp::ATAN2:
            case ExpressionOp::MIN:
            case ExpressionOp::MAX:
                return -1;
            default:
                return 0;
            }
        }

        // Recursive-descent parser that writes the postfix program.
        //   sum     := product (('+' | '-') product)*
        //   product := unary (('*' | '/') unary)*
        //   unary   := ('+' | '-') unary | power
        //   power   := primary ('^' unary)?
        //   primary := number | name | name '(' sum (',' sum)* ')' | '(' sum ')'
        // Every recursion passes through ParseUnary, which counts the depth.
        class Parser
        {
            public:
            Parser(std::string_view text, std::span<const ExpressionParameter> parameters, std::span<const std::string> variables, std::vector<ExpressionInstruction>& program, ExpressionError& error)
                : mText(text),
                  mParameters(parameters),
                  mVariables(variables),
                  mProgram(program),
                  mError(error)
            {
            }

            // The whole text. Returns false with the error set.
            bool Run()
            {
                SkipSpace();
                if(AtEnd())
                    return Fail(0, "the expression is empty");
                if(!ParseSum())
                    return false;
                if(!AtEnd())
                    return Fail(mPosition, "unexpected " + DescribeHere() + "; expected an operator or the end of the expression");
                return true;
            }

            bool UsesTime() const { return mUsesTime; }

            private:
            bool AtEnd() const { return mPosition >= mText.size(); }
            char Here() const { return mText[mPosition]; }

            void SkipSpace()
            {
                while(!AtEnd() && (Here() == ' ' || Here() == '\t'))
                    mPosition++;
            }

            // The operator of a level at the current position, or nullptr.
            const ExpressionOperator* OperatorHere(ExpressionOperatorLevel level) const
            {
                return AtEnd() ? nullptr : findOperator(Here(), level);
            }

            // Consumes the character if it is next (and the spaces after it).
            bool Accept(char c)
            {
                if(AtEnd() || Here() != c)
                    return false;
                mPosition++;
                SkipSpace();
                return true;
            }

            bool Fail(uint32_t position, std::string message)
            {
                mError.Position = position;
                mError.Message = std::move(message);
                return false;
            }

            // What is at the current position, for a message: "the end of the expression", "'x1'", "a number", "'*'".
            std::string DescribeHere() const
            {
                if(AtEnd())
                    return "the end of the expression";
                const char c = Here();
                if(isNameStart(c))
                {
                    uint32_t end = mPosition;
                    while(end < mText.size() && isNamePart(mText[end]))
                        end++;
                    return quoteName(mText.substr(mPosition, end - mPosition));
                }
                if(isDigit(c))
                    return "a number";
                if(c > ' ' && c <= '~')
                    return "'" + std::string(1, c) + "'";
                constexpr char Hex[] = "0123456789abcdef";
                const uint8_t byte = static_cast<uint8_t>(c);
                return std::string("the byte 0x") + Hex[byte >> 4] + Hex[byte & 15];
            }

            // Appends an instruction; `position` is where its text starts, for the error if the program needs too
            // many values at once.
            bool Emit(ExpressionOp op, double number, uint32_t position)
            {
                if(mProgram.size() >= ExpressionMaxProgram)
                    return Fail(position, "the expression has too many operations");
                if(stackChange(op) > 0)
                {
                    if(mStackDepth >= ExpressionMaxStack)
                        return Fail(position, "the expression is too complex: it needs more than " + std::to_string(ExpressionMaxStack) + " intermediate values at once");
                    mStackDepth++;
                }
                else if(stackChange(op) < 0)
                {
                    mStackDepth--;
                }
                mProgram.push_back({op, number});
                return true;
            }

            bool ParseSum()
            {
                if(!ParseProduct())
                    return false;
                while(const ExpressionOperator* found = OperatorHere(ExpressionOperatorLevel::SUM))
                {
                    const uint32_t position = mPosition;
                    mPosition++;
                    SkipSpace();
                    if(!ParseProduct() || !Emit(found->Op, 0.0, position))
                        return false;
                }
                return true;
            }

            bool ParseProduct()
            {
                if(!ParseUnary())
                    return false;
                while(const ExpressionOperator* found = OperatorHere(ExpressionOperatorLevel::PRODUCT))
                {
                    const uint32_t position = mPosition;
                    mPosition++;
                    SkipSpace();
                    if(!ParseUnary() || !Emit(found->Op, 0.0, position))
                        return false;
                }
                return true;
            }

            // Every nesting (a parenthesis, a function argument, a sign, an exponent) enters here once more, so this
            // is where the depth is bounded. The outermost call is level 0.
            bool ParseUnary()
            {
                if(mDepth > ExpressionMaxDepth)
                    return Fail(mPosition, "the expression is nested too deeply (more than " + std::to_string(ExpressionMaxDepth) + " levels)");
                mDepth++;
                const bool ok = ParseSigned();
                mDepth--;
                return ok;
            }

            bool ParseSigned()
            {
                if(const ExpressionOperator* sign = OperatorHere(ExpressionOperatorLevel::SIGN))
                {
                    const uint32_t position = mPosition;
                    mPosition++;
                    SkipSpace();
                    if(!ParseUnary())
                        return false;
                    return !sign->Emits || Emit(sign->Op, 0.0, position);
                }
                return ParsePower();
            }

            bool ParsePower()
            {
                if(!ParsePrimary())
                    return false;
                if(const ExpressionOperator* power = OperatorHere(ExpressionOperatorLevel::POWER))
                {
                    const uint32_t position = mPosition;
                    mPosition++;
                    SkipSpace();
                    // the exponent is a unary: it may carry a sign, and a further '^' inside it makes the operator
                    // right associative
                    if(!ParseUnary() || !Emit(power->Op, 0.0, position))
                        return false;
                }
                return true;
            }

            bool ParsePrimary()
            {
                if(AtEnd())
                    return Fail(mPosition, "unexpected end of the expression; expected a number, a name or '('");
                const char c = Here();
                if(isDigit(c) || (c == '.' && mPosition + 1 < mText.size() && isDigit(mText[mPosition + 1])))
                    return ParseNumber();
                if(isNameStart(c))
                    return ParseName();
                if(c == '(')
                {
                    const uint32_t open = mPosition;
                    mPosition++;
                    SkipSpace();
                    if(!ParseSum())
                        return false;
                    return Close(open);
                }
                return Fail(mPosition, "unexpected " + DescribeHere() + "; expected a number, a name or '('");
            }

            // The ')' that closes the '(' at `open`.
            bool Close(uint32_t open)
            {
                if(!Accept(')'))
                    return Fail(mPosition, "expected ')' to close the '(' at position " + std::to_string(open) + ", found " + DescribeHere());
                return true;
            }

            // digits [ '.' digits ] [ ('e' | 'E') [ '+' | '-' ] digits ], or '.' digits ...
            bool ParseNumber()
            {
                const uint32_t start = mPosition;
                while(!AtEnd() && isDigit(Here()))
                    mPosition++;
                if(!AtEnd() && Here() == '.')
                {
                    mPosition++;
                    while(!AtEnd() && isDigit(Here()))
                        mPosition++;
                }
                if(!AtEnd() && (Here() == 'e' || Here() == 'E'))
                {
                    mPosition++;
                    if(!AtEnd() && (Here() == '+' || Here() == '-'))
                        mPosition++;
                    if(AtEnd() || !isDigit(Here()))
                        return Fail(mPosition, "the exponent of the number has no digits; found " + DescribeHere());
                    while(!AtEnd() && isDigit(Here()))
                        mPosition++;
                }
                if(!AtEnd() && Here() == '.')
                    return Fail(mPosition, "malformed number: a second '.'");
                double value = 0.0;
                const char* first = mText.data() + start;
                const char* last = mText.data() + mPosition;
                const std::from_chars_result result = std::from_chars(first, last, value);
                if(result.ec == std::errc::result_out_of_range)
                    return Fail(start, "the number is out of the range of a double");
                if(result.ec != std::errc() || result.ptr != last)
                    return Fail(start, "malformed number");
                SkipSpace();
                return Emit(ExpressionOp::NUMBER, value, start);
            }

            // The variable, a constant, a user parameter, or a function call.
            bool ParseName()
            {
                const uint32_t start = mPosition;
                while(!AtEnd() && isNamePart(Here()))
                    mPosition++;
                const std::string_view name = mText.substr(start, mPosition - start);
                SkipSpace();
                const bool called = !AtEnd() && Here() == '(';

                const Symbol* symbol = findSymbol(name);
                if(symbol != nullptr && symbol->Arity > 0)
                {
                    if(!called)
                        return Fail(start, "the function " + quoteName(name) + " needs its argument" + (symbol->Arity > 1 ? "s" : "") + " in parentheses");
                    return ParseCall(*symbol, start);
                }
                double number = 0.0;
                ExpressionOp op = ExpressionOp::NUMBER;
                if(symbol != nullptr)
                {
                    op = symbol->Op;
                    number = symbol->Number;
                }
                else
                {
                    const ExpressionParameter* parameter = nullptr;
                    for(const ExpressionParameter& candidate : mParameters)
                    {
                        if(candidate.Name == name)
                        {
                            parameter = &candidate;
                            break;
                        }
                    }
                    if(parameter != nullptr)
                    {
                        number = parameter->Value;
                    }
                    else
                    {
                        //a variable: its index travels in the instruction's number
                        uint32_t index = 0;
                        while(index < mVariables.size() && mVariables[index] != name)
                            index++;
                        if(index == mVariables.size())
                            return Fail(start, "unknown name " + quoteName(name));
                        op = ExpressionOp::VARIABLE;
                        number = static_cast<double>(index);
                    }
                }
                if(called)
                    return Fail(start, quoteName(name) + " is not a function");
                if(op == ExpressionOp::TIME)
                    mUsesTime = true;
                return Emit(op, number, start);
            }

            // The arguments of a function; the current position is its '('.
            bool ParseCall(const Symbol& symbol, uint32_t start)
            {
                const uint32_t open = mPosition;
                mPosition++;
                SkipSpace();
                const std::string takes = "the function " + quoteName(symbol.Name) + " takes " + std::to_string(symbol.Arity) + (symbol.Arity > 1 ? " arguments" : " argument");
                for(uint32_t count = 0; count < symbol.Arity; count++)
                {
                    if(!AtEnd() && Here() == ')')
                        return Fail(mPosition, takes + ", found " + std::to_string(count));
                    if(!ParseSum())
                        return false;
                    if(count + 1 < symbol.Arity)
                    {
                        if(!AtEnd() && Here() == ')')
                            return Fail(mPosition, takes + ", found " + std::to_string(count + 1));
                        if(!Accept(','))
                            return Fail(mPosition, "expected ',' before the next argument of " + quoteName(symbol.Name) + ", found " + DescribeHere());
                    }
                }
                if(!AtEnd() && Here() == ',')
                    return Fail(mPosition, takes + ", found more");
                if(!Close(open))
                    return false;
                return Emit(symbol.Op, 0.0, start);
            }

            std::string_view mText;
            std::span<const ExpressionParameter> mParameters;
            std::span<const std::string> mVariables;
            std::vector<ExpressionInstruction>& mProgram;
            ExpressionError& mError;
            uint32_t mPosition = 0;
            uint32_t mDepth = 0;  // nested ParseUnary calls
            uint32_t mStackDepth = 0;  // values the program written so far leaves on the stack
            bool mUsesTime = false;
        };

        // The parameter list: identifiers, unique, none with a name of the language.
        bool checkParameters(std::span<const ExpressionParameter> parameters, ExpressionError& error)
        {
            for(uint32_t i = 0; i < parameters.size(); i++)
            {
                const std::string& name = parameters[i].Name;
                std::string problem;
                if(!isName(name))
                    problem = "the parameter name " + quoteName(name) + " is not a valid name (letters, digits and '_', not starting with a digit)";
                else if(findSymbol(name) != nullptr)
                    problem = "the parameter name " + quoteName(name) + " is reserved: it is the variable, a constant or a function";
                for(uint32_t j = 0; j < i && problem.empty(); j++)
                {
                    if(parameters[j].Name == name)
                        problem = "the parameter " + quoteName(name) + " is given twice";
                }
                if(!problem.empty())
                {
                    error.Position = 0;
                    error.Message = std::move(problem);
                    return false;
                }
            }
            return true;
        }

        // The variable names: identifiers, unique, none with a name of the language or of a parameter.
        bool checkVariables(std::span<const std::string> variables, std::span<const ExpressionParameter> parameters, ExpressionError& error)
        {
            for(uint32_t i = 0; i < variables.size(); i++)
            {
                const std::string& name = variables[i];
                std::string problem;
                if(!isName(name))
                    problem = "the variable name " + quoteName(name) + " is not a valid name (letters, digits and '_', not starting with a digit)";
                else if(findSymbol(name) != nullptr)
                    problem = "the variable name " + quoteName(name) + " is reserved: it is the variable t, a constant or a function";
                for(uint32_t j = 0; j < i && problem.empty(); j++)
                {
                    if(variables[j] == name)
                        problem = "the variable " + quoteName(name) + " is given twice";
                }
                for(uint32_t j = 0; j < parameters.size() && problem.empty(); j++)
                {
                    if(parameters[j].Name == name)
                        problem = "the variable " + quoteName(name) + " has the name of a parameter";
                }
                if(!problem.empty())
                {
                    error.Position = 0;
                    error.Message = std::move(problem);
                    return false;
                }
            }
            return true;
        }

        // y = f(u) with f(u) = `f`, f'(u) = `d1`, f''(u) = `d2`: y' = f'(u) u', y'' = f''(u) u'^2 + f'(u) u''.
        // An argument that does not depend on t has the derivatives 0 whatever f'(u) is: sqrt(0) has f' = inf, and
        // inf * 0 would be NaN.
        ExpressionValue chain(const ExpressionValue& u, double f, double d1, double d2)
        {
            if(u.First == 0.0 && u.Second == 0.0)
                return {f, 0.0, 0.0};
            return {f, d1 * u.First, d2 * u.First * u.First + d1 * u.Second};
        }

        ExpressionValue multiply(const ExpressionValue& u, const ExpressionValue& v)
        {
            //(uv)' = u'v + uv', (uv)'' = u''v + 2u'v' + uv''
            return {u.Value * v.Value, u.First * v.Value + u.Value * v.First, u.Second * v.Value + 2.0 * u.First * v.First + u.Value * v.Second};
        }

        ExpressionValue divide(const ExpressionValue& u, const ExpressionValue& v)
        {
            //y = u/v: from u = yv, u' = y'v + yv' and u'' = y''v + 2y'v' + yv''
            const double y = u.Value / v.Value;
            const double first = (u.First - y * v.First) / v.Value;
            const double second = (u.Second - 2.0 * first * v.First - y * v.Second) / v.Value;
            return {y, first, second};
        }

        ExpressionValue power(const ExpressionValue& u, const ExpressionValue& v)
        {
            const double y = std::pow(u.Value, v.Value);
            if(v.First == 0.0 && v.Second == 0.0)
            {
                // exponent n constant in t: y' = n u^(n-1) u', y'' = n(n-1) u^(n-2) u'^2 + n u^(n-1) u''. Valid for a
                // negative base with an integer n. n = 0, 1 and 2 are written out, because at u = 0 the general
                // form multiplies 0 by an infinite u^(n-1) or u^(n-2).
                const double n = v.Value;
                if(n == 0.0 || (u.First == 0.0 && u.Second == 0.0))
                    return {y, 0.0, 0.0};
                if(n == 1.0)
                    return {y, u.First, u.Second};
                if(n == 2.0)
                    return {y, 2.0 * u.Value * u.First, 2.0 * u.First * u.First + 2.0 * u.Value * u.Second};
                const double p1 = std::pow(u.Value, n - 1.0);
                const double p2 = std::pow(u.Value, n - 2.0);
                return {y, n * p1 * u.First, n * (n - 1.0) * p2 * u.First * u.First + n * p1 * u.Second};
            }
            // y = exp(w) with w = v ln u (u > 0): y' = y w', y'' = y (w'' + w'^2),
            // w' = v' ln u + v u'/u, w'' = v'' ln u + 2 v' u'/u + v (u''/u - (u'/u)^2)
            const double lnu = std::log(u.Value);
            const double ratio = u.First / u.Value;
            const double w1 = v.First * lnu + v.Value * ratio;
            const double w2 = v.Second * lnu + 2.0 * v.First * ratio + v.Value * (u.Second / u.Value - ratio * ratio);
            return {y, y * w1, y * (w2 + w1 * w1)};
        }

        ExpressionValue arctangent2(const ExpressionValue& y, const ExpressionValue& x)
        {
            // z = atan2(y, x): z' = N / r2 with N = x y' - y x' and r2 = x^2 + y^2; N' = x y'' - y x'',
            // r2' = 2 (x x' + y y'), so z'' = (N' r2 - N r2') / r2^2
            const double r2 = x.Value * x.Value + y.Value * y.Value;
            const double n = x.Value * y.First - y.Value * x.First;
            const double n1 = x.Value * y.Second - y.Value * x.Second;
            const double r21 = 2.0 * (x.Value * x.First + y.Value * y.First);
            const double value = std::atan2(y.Value, x.Value);
            if(n == 0.0 && n1 == 0.0)
                return {value, 0.0, 0.0};  // constant arguments (also atan2(0, 0), where r2 = 0)
            return {value, n / r2, (n1 * r2 - n * r21) / (r2 * r2)};
        }

        // One function of one argument.
        ExpressionValue apply(ExpressionOp op, const ExpressionValue& u)
        {
            const double x = u.Value;
            switch(op)
            {
            case ExpressionOp::NEGATE:
                return {-u.Value, -u.First, -u.Second};
            case ExpressionOp::SIN:
            {
                const double s = std::sin(x);
                return chain(u, s, std::cos(x), -s);
            }
            case ExpressionOp::COS:
            {
                const double c = std::cos(x);
                return chain(u, c, -std::sin(x), -c);
            }
            case ExpressionOp::TAN:
            {
                // tan' = 1 + tan^2, tan'' = 2 tan (1 + tan^2)
                const double tangent = std::tan(x);
                const double d1 = 1.0 + tangent * tangent;
                return chain(u, tangent, d1, 2.0 * tangent * d1);
            }
            case ExpressionOp::ASIN:
            {
                // asin' = (1 - x^2)^(-1/2), asin'' = x (1 - x^2)^(-3/2)
                const double d1 = 1.0 / std::sqrt(1.0 - x * x);
                return chain(u, std::asin(x), d1, x * d1 * d1 * d1);
            }
            case ExpressionOp::ACOS:
            {
                // the negatives of asin's
                const double d1 = 1.0 / std::sqrt(1.0 - x * x);
                return chain(u, std::acos(x), -d1, -x * d1 * d1 * d1);
            }
            case ExpressionOp::ATAN:
            {
                // atan' = 1 / (1 + x^2), atan'' = -2x / (1 + x^2)^2
                const double d1 = 1.0 / (1.0 + x * x);
                return chain(u, std::atan(x), d1, -2.0 * x * d1 * d1);
            }
            case ExpressionOp::SINH:
            {
                const double s = std::sinh(x);
                return chain(u, s, std::cosh(x), s);
            }
            case ExpressionOp::COSH:
            {
                const double c = std::cosh(x);
                return chain(u, c, std::sinh(x), c);
            }
            case ExpressionOp::TANH:
            {
                // tanh' = 1 - tanh^2, tanh'' = -2 tanh (1 - tanh^2)
                const double tangent = std::tanh(x);
                const double d1 = 1.0 - tangent * tangent;
                return chain(u, tangent, d1, -2.0 * tangent * d1);
            }
            case ExpressionOp::EXP:
            {
                const double value = std::exp(x);
                return chain(u, value, value, value);
            }
            case ExpressionOp::LOG:
                return chain(u, std::log(x), 1.0 / x, -1.0 / (x * x));
            case ExpressionOp::LOG10:
                return chain(u, std::log10(x), 1.0 / (x * std::numbers::ln10), -1.0 / (x * x * std::numbers::ln10));
            case ExpressionOp::SQRT:
            {
                // sqrt' = 1 / (2 sqrt x), sqrt'' = -1 / (4 x sqrt x)
                const double root = std::sqrt(x);
                return chain(u, root, 0.5 / root, -0.25 / (x * root));
            }
            case ExpressionOp::ABS:
            {
                // the sign of the argument times its derivatives; 0 at the kink
                const double sign = x > 0.0 ? 1.0 : (x < 0.0 ? -1.0 : 0.0);
                return {std::fabs(x), sign * u.First, sign * u.Second};
            }
            case ExpressionOp::STEP:
                return {x >= 0.0 ? 1.0 : 0.0, 0.0, 0.0};
            default:
                return u;
            }
        }

        // One operation of two arguments.
        ExpressionValue apply(ExpressionOp op, const ExpressionValue& u, const ExpressionValue& v)
        {
            switch(op)
            {
            case ExpressionOp::ADD:
                return {u.Value + v.Value, u.First + v.First, u.Second + v.Second};
            case ExpressionOp::SUBTRACT:
                return {u.Value - v.Value, u.First - v.First, u.Second - v.Second};
            case ExpressionOp::MULTIPLY:
                return multiply(u, v);
            case ExpressionOp::DIVIDE:
                return divide(u, v);
            case ExpressionOp::POWER:
                return power(u, v);
            case ExpressionOp::ATAN2:
                return arctangent2(u, v);
            case ExpressionOp::MIN:
                // the selected argument with its derivatives; the first one if both are equal
                return v.Value < u.Value ? v : u;
            case ExpressionOp::MAX:
                return v.Value > u.Value ? v : u;
            default:
                return u;
            }
        }
    }

    std::span<const ExpressionSymbol> getExpressionSymbols()
    {
        return Symbols;
    }

    std::span<const ExpressionOperator> getExpressionOperators()
    {
        return Operators;
    }

    bool isFinite(const ExpressionValue& value)
    {
        return std::isfinite(value.Value) && std::isfinite(value.First) && std::isfinite(value.Second);
    }

    std::optional<Expression> Expression::Parse(std::string_view text, std::span<const ExpressionParameter> parameters, ExpressionError& error)
    {
        return Parse(text, parameters, std::span<const std::string>(), error);
    }

    std::optional<Expression> Expression::Parse(std::string_view text, std::span<const ExpressionParameter> parameters, std::span<const std::string> variables, ExpressionError& error)
    {
        ExpressionError found;
        if(!checkParameters(parameters, found) || !checkVariables(variables, parameters, found))
        {
            error = std::move(found);
            return std::nullopt;
        }
        if(text.size() > ExpressionMaxLength)
        {
            error.Position = ExpressionMaxLength;
            error.Message = "the expression is longer than " + std::to_string(ExpressionMaxLength) + " bytes";
            return std::nullopt;
        }
        Expression expression;
        Parser parser(text, parameters, variables, expression.mProgram, found);
        if(!parser.Run())
        {
            error = std::move(found);
            return std::nullopt;
        }
        expression.mText = std::string(text);
        expression.mDependsOnTime = parser.UsesTime();
        expression.mVariableCount = static_cast<uint32_t>(variables.size());
        return expression;
    }

    ExpressionValue Expression::Evaluate(double t) const
    {
        return Evaluate(t, std::span<const double>());
    }

    ExpressionValue Expression::Evaluate(double t, std::span<const double> variables) const
    {
        // Parse has checked that the program never holds more than ExpressionMaxStack values and never takes more
        // than it has put there.
        ExpressionValue stack[ExpressionMaxStack];
        uint32_t count = 0;
        for(const ExpressionInstruction& instruction : mProgram)
        {
            switch(stackChange(instruction.Op))
            {
            case 1:
                if(instruction.Op == ExpressionOp::VARIABLE)
                {
                    //the index was written by Parse from the list of names: a whole number below the name count
                    const uint32_t index = static_cast<uint32_t>(instruction.Number);
                    stack[count] = ExpressionValue{index < variables.size() ? variables[index] : 0.0, 0.0, 0.0};
                }
                else
                {
                    stack[count] = instruction.Op == ExpressionOp::TIME ? ExpressionValue{t, 1.0, 0.0} : ExpressionValue{instruction.Number, 0.0, 0.0};
                }
                count++;
                break;
            case 0:
                stack[count - 1] = apply(instruction.Op, stack[count - 1]);
                break;
            default:
                stack[count - 2] = apply(instruction.Op, stack[count - 2], stack[count - 1]);
                count--;
                break;
            }
        }
        return stack[0];
    }

    bool Expression::DependsOnTime() const
    {
        return mDependsOnTime;
    }

    uint32_t Expression::GetVariableCount() const
    {
        return mVariableCount;
    }

    const std::string& Expression::GetText() const
    {
        return mText;
    }
}
