# A validated spoken request with a NAMED target, for the task manager.
# "Come here" keeps its own ComeHereIntent (acoustic path); everything whose
# target is a word - a taught location, an object class - arrives here.
std_msgs/Header header
# go_to_location | find_object
string kind
# Taught location name or object class as resolved by the interpreter.
string target
# Optional disambiguation: room, colour, relative position.
string qualifier
string transcript
builtin_interfaces/Time t_start
builtin_interfaces/Time t_end
# grammar | llm - which interpreter produced it (comparison A1).
string source
string task_id
uint32 attempt_id
