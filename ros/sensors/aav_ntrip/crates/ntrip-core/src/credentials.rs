//! The caster's login: never in git, never in a log.
//!
//! Read from, in order:
//! 1. the environment: `AAV_NTRIP_USER` and `AAV_NTRIP_PASSWORD`;
//! 2. an untracked file of `key=value` lines (`user=`, `password=`), by default
//!    `~/.config/aav/ntrip.env`, which should be readable by its owner only.
//!
//! Neither: no login (some casters, such as RTK2go, take any e-mail as the user).

use std::fmt;

/// The environment variable for the user.
pub const USER_VAR: &str = "AAV_NTRIP_USER";
/// The environment variable for the password.
pub const PASSWORD_VAR: &str = "AAV_NTRIP_PASSWORD";

/// A user and password. `Debug` and `Display` never show the password.
#[derive(Clone, PartialEq, Eq)]
pub struct Credentials {
    user: String,
    password: String,
}

/// A credentials file that can't be used.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CredentialsError {
    /// A line that isn't `key=value`, a comment or blank: its number (from 1).
    BadLine(usize),
    /// A key other than `user` and `password`: its line number.
    UnknownKey(usize),
    /// A password with no user, or a user with no password.
    Half,
}

impl fmt::Display for CredentialsError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        // Never the line's text: it may hold the password.
        match self {
            Self::BadLine(n) => write!(f, "line {n} isn't key=value"),
            Self::UnknownKey(n) => write!(f, "line {n}: only user= and password= are read"),
            Self::Half => write!(f, "a user needs a password, and a password a user"),
        }
    }
}

impl std::error::Error for CredentialsError {}

impl Credentials {
    pub fn new(user: impl Into<String>, password: impl Into<String>) -> Self {
        Self {
            user: user.into(),
            password: password.into(),
        }
    }

    pub fn user(&self) -> &str {
        &self.user
    }

    pub fn password(&self) -> &str {
        &self.password
    }

    /// From the environment's two values, if both are set and not empty.
    pub fn from_env_values(user: Option<String>, password: Option<String>) -> Option<Self> {
        match (user, password) {
            (Some(u), Some(p)) if !u.is_empty() => Some(Self::new(u, p)),
            _ => None,
        }
    }

    /// From a file's text. `Ok(None)`: the file has neither key.
    ///
    /// # Errors
    ///
    /// A [`CredentialsError`] for a line that is not `key=value`, an unknown key, or only one of
    /// the two keys.
    pub fn parse(text: &str) -> Result<Option<Self>, CredentialsError> {
        let mut user = None;
        let mut password = None;
        for (i, raw) in text.lines().enumerate() {
            let line = raw.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let (key, value) = line
                .split_once('=')
                .ok_or(CredentialsError::BadLine(i + 1))?;
            let value = value.trim().trim_matches('"').to_string();
            match key.trim() {
                "user" => user = Some(value),
                "password" => password = Some(value),
                _ => return Err(CredentialsError::UnknownKey(i + 1)),
            }
        }
        match (user, password) {
            (None, None) => Ok(None),
            (Some(u), Some(p)) if !u.is_empty() => Ok(Some(Self::new(u, p))),
            _ => Err(CredentialsError::Half),
        }
    }
}

impl fmt::Debug for Credentials {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("Credentials")
            .field("user", &self.user)
            .field("password", &"<hidden>")
            .finish()
    }
}

impl fmt::Display for Credentials {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "user {}", self.user)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_file() {
        let text = "# the caster's login\nuser = someone\npassword=\"p=w\"\n\n";
        let c = Credentials::parse(text).expect("valid").expect("both keys");
        assert_eq!((c.user(), c.password()), ("someone", "p=w"));
        assert_eq!(Credentials::parse("# nothing\n"), Ok(None));
        assert_eq!(Credentials::parse("user=a\n"), Err(CredentialsError::Half));
        assert_eq!(Credentials::parse("x\n"), Err(CredentialsError::BadLine(1)));
        assert_eq!(
            Credentials::parse("user=a\nhost=b\n"),
            Err(CredentialsError::UnknownKey(2))
        );
    }

    #[test]
    fn the_environment() {
        let c = Credentials::from_env_values(Some("u".into()), Some(String::new()));
        assert_eq!(c, Some(Credentials::new("u", "")));
        assert_eq!(
            Credentials::from_env_values(Some(String::new()), None),
            None
        );
        assert_eq!(Credentials::from_env_values(None, Some("p".into())), None);
    }

    #[test]
    fn the_password_never_prints() {
        let c = Credentials::new("someone", "s3cret-value");
        assert!(!format!("{c:?}").contains("s3cret"));
        assert!(!format!("{c}").contains("s3cret"));
        let e = Credentials::parse("password=s3cret-value\nnonsense").unwrap_err();
        assert!(!e.to_string().contains("s3cret"));
    }
}
