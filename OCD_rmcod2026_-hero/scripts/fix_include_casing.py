#!/usr/bin/env python3
import os
import re
import sys

def get_all_files(root_dir):
    file_list = []
    for root, dirs, files in os.walk(root_dir):
        if '.git' in dirs:
            dirs.remove('.git')  # Don't visit .git directories
        for file in files:
            # Store relative path from root_dir
            full_path = os.path.join(root, file)
            rel_path = os.path.relpath(full_path, root_dir)
            file_list.append(rel_path)
    return file_list

def fix_includes(file_path, all_files_map):
    with open(file_path, 'r', encoding='utf-8', errors='ignore') as f:
        lines = f.readlines()

    new_lines = []
    modified = False

    # Regex to match #include "..." or #include <...>
    include_pattern = re.compile(r'^\s*#\s*include\s+(["<])([^">]+)([">])')

    for line in lines:
        match = include_pattern.match(line)
        if match:
            quote_start, include_path, quote_end = match.groups()

            # Check if the include path exists case-sensitively (we can't easily check this without include paths)
            # But we can check if we can find a match in our all_files list that ends with this path

            # We want to find a file in all_files that ends with 'include_path' (case-insensitive)
            # and replace 'include_path' with the casing from that file.

            lower_include_path = include_path.lower()

            # Find candidates
            candidates = []
            for actual_path in all_files_map:
                # Check if actual_path ends with include_path (case-insensitive)
                # We use / as separator.
                # We need to be careful. If include is "pid.h", we match "Inc/PID.h".
                # But we only want to replace the casing of "pid.h" to "PID.h".
                # If include is "Inc/pid.h", we match "Inc/PID.h", and replace to "Inc/PID.h".

                # Normalizing separators
                norm_actual = actual_path.replace('\\', '/')
                norm_include = include_path.replace('\\', '/')

                if norm_actual.lower().endswith(norm_include.lower()):
                    # Check if it's a valid suffix match (boundary check)
                    # e.g. "rapid.h" should not match "pid.h"
                    # So the character before the match must be a separator or it must be the start of string

                    suffix_len = len(norm_include)
                    if len(norm_actual) == suffix_len or norm_actual[-suffix_len-1] == '/':
                        candidates.append(actual_path)

            if candidates:
                # If we found matches, pick the best one based on proximity to the current file.
                # We calculate the number of common path components.

                best_match = None
                best_score = -1

                current_file_parts = file_path.replace('\\', '/').split('/')
                # Remove filename from current path to get directory parts
                current_dir_parts = current_file_parts[:-1]

                for cand in candidates:
                    cand_parts = cand.replace('\\', '/').split('/')
                    # Calculate common prefix length with current file's directory
                    score = 0
                    min_len = min(len(current_dir_parts), len(cand_parts))
                    for i in range(min_len):
                        if current_dir_parts[i] == cand_parts[i]:
                            score += 1
                        else:
                            break

                    if score > best_score:
                        best_score = score
                        best_match = cand
                    elif score == best_score:
                        # Tie-breaker? Maybe prefer shorter paths or just keep first found?
                        # For now, keep first found (which is arbitrary but stable-ish)
                        pass

                # Extract the last len(include_path) characters from best_match
                correct_casing = best_match[-len(include_path):]

                if correct_casing != include_path:
                    # Replace
                    line = line.replace(include_path, correct_casing)
                    modified = True
                    # print(f"Fixed {include_path} -> {correct_casing} in {file_path}")

        new_lines.append(line)

    if modified:
        with open(file_path, 'w', encoding='utf-8') as f:
            f.writelines(new_lines)
        return True
    return False

def main():
    root_dir = os.getcwd()
    all_files = get_all_files(root_dir)

    # Filter for C/C++ files to process
    extensions = ('.c', '.cpp', '.h', '.hpp')
    files_to_check = [f for f in all_files if f.lower().endswith(extensions)]

    # If arguments are provided (by pre-commit), only check those files
    if len(sys.argv) > 1:
        files_to_check = [f for f in sys.argv[1:] if f.lower().endswith(extensions)]

    for file_path in files_to_check:
        if os.path.exists(file_path):
            fix_includes(file_path, all_files)

if __name__ == "__main__":
    main()
