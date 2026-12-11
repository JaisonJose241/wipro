uint32 order_id             # ex "1"
string[] items           # ex ["cereal_box", "bottle"]; empty -> use text
string text              # optional natural-language order (used later by the LLM parser)