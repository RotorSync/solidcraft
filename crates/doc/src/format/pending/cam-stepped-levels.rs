//! CAM stepped pockets and their rest passes save the connected floor indices in
//! `CamOperation.member_faces`. The primary face still sets the absolute floor.
//! Older designs omit the list and retain single-face planning. The last release
//! opens newer designs with a warning and preserves fields it cannot read.
