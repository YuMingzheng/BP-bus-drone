package Parameters;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * 一个极简 JSON 解析器（无外部依赖）。\n
 *
 * 目标：让该工程在没有 json-simple / org.json 依赖的环境下也能编译与运行。\n
 *
 * 支持：\n
 * - object / array / string / number / boolean / null\n
 * - 仅覆盖本项目实例文件解析所需能力（并非完整 JSON 标准实现）。\n
 */
public class SimpleJson {
    public static Object parse(String text) {
        if (text == null) {
            throw new IllegalArgumentException("json text is null");
        }
        Parser p = new Parser(text);
        Object v = p.parseValue();
        p.skipWhitespace();
        if (!p.eof()) {
            throw new IllegalArgumentException("extra characters after json");
        }
        return v;
    }

    private static final class Parser {
        private final String s;
        private int i;

        Parser(String s) {
            this.s = s;
            this.i = 0;
        }

        boolean eof() {
            return i >= s.length();
        }

        void skipWhitespace() {
            while (!eof()) {
                char c = s.charAt(i);
                if (c == ' ' || c == '\t' || c == '\n' || c == '\r') {
                    i++;
                } else {
                    break;
                }
            }
        }

        Object parseValue() {
            skipWhitespace();
            if (eof()) {
                throw new IllegalArgumentException("unexpected end of json");
            }
            char c = s.charAt(i);
            if (c == '{') {
                return parseObject();
            }
            if (c == '[') {
                return parseArray();
            }
            if (c == '"') {
                return parseString();
            }
            if (c == 't' || c == 'f') {
                return parseBoolean();
            }
            if (c == 'n') {
                return parseNull();
            }
            if (c == '-' || (c >= '0' && c <= '9')) {
                return parseNumber();
            }
            throw new IllegalArgumentException("unexpected char at " + i + ": " + c);
        }

        Map<String, Object> parseObject() {
            expect('{');
            skipWhitespace();

            HashMap<String, Object> obj = new HashMap<>();
            if (peek('}')) {
                expect('}');
                return obj;
            }

            while (true) {
                skipWhitespace();
                String key = parseString();
                skipWhitespace();
                expect(':');
                Object value = parseValue();
                obj.put(key, value);
                skipWhitespace();
                if (peek('}')) {
                    expect('}');
                    return obj;
                }
                expect(',');
            }
        }

        List<Object> parseArray() {
            expect('[');
            skipWhitespace();
            ArrayList<Object> arr = new ArrayList<>();
            if (peek(']')) {
                expect(']');
                return arr;
            }
            while (true) {
                Object v = parseValue();
                arr.add(v);
                skipWhitespace();
                if (peek(']')) {
                    expect(']');
                    return arr;
                }
                expect(',');
            }
        }

        String parseString() {
            expect('"');
            StringBuilder sb = new StringBuilder();
            while (!eof()) {
                char c = s.charAt(i++);
                if (c == '"') {
                    return sb.toString();
                }
                if (c == '\\') {
                    if (eof()) {
                        throw new IllegalArgumentException("bad escape at end");
                    }
                    char e = s.charAt(i++);
                    switch (e) {
                        case '"':
                        case '\\':
                        case '/':
                            sb.append(e);
                            break;
                        case 'b':
                            sb.append('\b');
                            break;
                        case 'f':
                            sb.append('\f');
                            break;
                        case 'n':
                            sb.append('\n');
                            break;
                        case 'r':
                            sb.append('\r');
                            break;
                        case 't':
                            sb.append('\t');
                            break;
                        case 'u':
                            sb.append(parseUnicode());
                            break;
                        default:
                            throw new IllegalArgumentException("bad escape: \\" + e);
                    }
                } else {
                    sb.append(c);
                }
            }
            throw new IllegalArgumentException("unterminated string");
        }

        private char parseUnicode() {
            if (i + 4 > s.length()) {
                throw new IllegalArgumentException("bad unicode escape");
            }
            int code = 0;
            for (int k = 0; k < 4; k++) {
                char c = s.charAt(i++);
                code <<= 4;
                if (c >= '0' && c <= '9') {
                    code += (c - '0');
                } else if (c >= 'a' && c <= 'f') {
                    code += (c - 'a' + 10);
                } else if (c >= 'A' && c <= 'F') {
                    code += (c - 'A' + 10);
                } else {
                    throw new IllegalArgumentException("bad unicode hex: " + c);
                }
            }
            return (char) code;
        }

        Boolean parseBoolean() {
            if (s.startsWith("true", i)) {
                i += 4;
                return Boolean.TRUE;
            }
            if (s.startsWith("false", i)) {
                i += 5;
                return Boolean.FALSE;
            }
            throw new IllegalArgumentException("bad boolean at " + i);
        }

        Object parseNull() {
            if (s.startsWith("null", i)) {
                i += 4;
                return null;
            }
            throw new IllegalArgumentException("bad null at " + i);
        }

        Number parseNumber() {
            int start = i;
            if (peek('-')) {
                i++;
            }
            while (!eof()) {
                char c = s.charAt(i);
                if (c >= '0' && c <= '9') {
                    i++;
                } else {
                    break;
                }
            }
            if (!eof() && s.charAt(i) == '.') {
                i++;
                while (!eof()) {
                    char c = s.charAt(i);
                    if (c >= '0' && c <= '9') {
                        i++;
                    } else {
                        break;
                    }
                }
            }
            if (!eof() && (s.charAt(i) == 'e' || s.charAt(i) == 'E')) {
                i++;
                if (!eof() && (s.charAt(i) == '+' || s.charAt(i) == '-')) {
                    i++;
                }
                while (!eof()) {
                    char c = s.charAt(i);
                    if (c >= '0' && c <= '9') {
                        i++;
                    } else {
                        break;
                    }
                }
            }
            String num = s.substring(start, i);
            if (num.contains(".") || num.contains("e") || num.contains("E")) {
                return Double.parseDouble(num);
            }
            long v = Long.parseLong(num);
            if (v >= Integer.MIN_VALUE && v <= Integer.MAX_VALUE) {
                return (int) v;
            }
            return v;
        }

        void expect(char c) {
            skipWhitespace();
            if (eof() || s.charAt(i) != c) {
                throw new IllegalArgumentException("expect '" + c + "' at " + i);
            }
            i++;
        }

        boolean peek(char c) {
            skipWhitespace();
            return !eof() && s.charAt(i) == c;
        }
    }
}

