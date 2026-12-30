# Matching misheard names

`query_location` and `find_closest` match by meaning (MiniLM), so a misheard word can resolve to
something unrelated: "pair" (pear) matched `baseball`.

`HRI_ASR_MATCHING=true ./run.sh hri --gpsr` also compares spelling and sound. It is off by default.

- **Score** (`embeddings/asr_match.py`): `0.7 * embedding + 0.3 * lexical`, where `lexical` is the mean
  of the spelling ratio and the ratio of the consonant sounds, and anything under 0.4 counts as 0 because
  unrelated phrases reach that by chance. The stored embeddings do not change, so
  the DB does not need to be regenerated.
- **Places**: below `MIN_LOCATION_SCORE` (0.4) `query_location` returns nothing. GPSR then asks once
  which place the operator meant (`gpsr/unknown_locations.py`). If it still does not know it, that
  `go_to` fails instead of driving to another place.
- **Everything else** (objects, clothes, colors): only the order changes. There is no minimum, because a
  category such as "a drink" has a low score with the right object.

It cannot detect a word heard as another valid place ("bedroom" for "bathroom"); the confirmation of
the command covers that. If a map does not have a place that sounds like one it has, the closest one can
still pass the minimum ("bathroom" gives `bedroom` 0.62).

The score is not a cosine: a caller with its own `threshold` (Finals uses 0.5) has to tune it again
before turning this on.
